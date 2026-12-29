import json
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import jwt
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric import rsa
from flask import Flask

from tactigon_shapes.extensions.extension import Extension
from tactigon_shapes.modules.keys.extension import ShapeAuth

DEFAULT_MODULES = {
    "ChordLLM": True,
    "ChordML": "true",  # stringa: non deve abilitare
    "TSkin": 1,         # intero: non deve abilitare
    "Braccio": False,
    "Zion": True,
}


def _new_key():
    return rsa.generate_private_key(public_exponent=65537, key_size=2048)


def _public_pem(private_key) -> bytes:
    return private_key.public_key().public_bytes(
        serialization.Encoding.PEM,
        serialization.PublicFormat.SubjectPublicKeyInfo,
    )


def _extension_type(name: str) -> type[Extension]:
    return type(name, (Extension,), {
        "reset": lambda self: None,
        "get_shape_blocks": lambda self: {},
    })


class ShapeAuthTestCase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.private_key = _new_key()
        cls.public_pem = _public_pem(cls.private_key)
        cls.other_key = _new_key()

    @staticmethod
    def _reset_singleton():
        ShapeAuth._instance = None
        ShapeAuth._initialized = False

    def setUp(self):
        self._reset_singleton()
        self.addCleanup(self._reset_singleton)

        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)

        self.keys_path = Path(tmp.name) / "config" / "keys"
        self.keys_path.mkdir(parents=True)
        (self.keys_path / "shape-public.pem").write_bytes(self.public_pem)
        (self.keys_path / "config.json").write_text(
            json.dumps({
                "jwt_file": "shape.key",
                "public_key_file": "shape-public.pem",
                "leeway_seconds": 300,
            }),
            encoding="utf-8",
        )

        self.app = Flask(__name__)
        self.ctx = self.app.app_context()
        self.ctx.push()
        self.addCleanup(self.ctx.pop)

        self.auth: ShapeAuth | None = None
        self.write_token()

    def write_token(self, modules=None, *, exp=None, iat=None, key=None, drop=()):
        now = int(time.time())
        claims = {
            "jti": "test-license",
            "iat": now if iat is None else iat,
            "exp": now + 3600 if exp is None else exp,
            "module": DEFAULT_MODULES if modules is None else modules,
        }
        for name in drop:
            claims.pop(name)
        token = jwt.encode(claims, key or self.private_key, algorithm="RS256")
        self.write_raw_token(token)

    def write_raw_token(self, token: str):
        (self.keys_path / "shape.key").write_text(token, encoding="utf-8")

    def load(self) -> ShapeAuth:
        if self.auth is None:
            self.auth = ShapeAuth(str(self.keys_path))
        else:
            self.auth.load()
        return self.auth

    def register_extension(self, name: str) -> Extension:
        ext = _extension_type(name)()
        self.app.extensions[name] = ext
        return ext

    def assertDenied(self, module: str = "ChordLLM"):
        assert self.auth is not None
        self.assertFalse(self.auth.check_auth(_extension_type(module)))
        self.assertIsNotNone(self.auth.error_message)


class TestShapeAuthLoading(ShapeAuthTestCase):
    def test_valid_license_loads_as_singleton(self):
        auth = self.load()
        self.assertIs(ShapeAuth(), auth)
        self.assertNotIn(ShapeAuth.__name__, self.app.extensions)
        self.assertIsNone(auth.error_message)
        self.assertTrue(auth.check_auth(_extension_type("ChordLLM")))

    def test_calling_without_config_path_before_init_raises(self):
        with self.assertRaises(RuntimeError):
            ShapeAuth()

    def test_missing_token_file(self):
        (self.keys_path / "shape.key").unlink()
        self.load()
        self.assertDenied()

    def test_missing_public_key_file(self):
        (self.keys_path / "shape-public.pem").unlink()
        self.load()
        self.assertDenied()

    def test_malformed_token(self):
        self.write_raw_token("not-a-token")
        self.load()
        self.assertDenied()

    def test_valid_license_after_a_failed_one_resets_the_error(self):
        self.write_raw_token("not-a-token")
        self.load()
        self.assertDenied()

        self.write_token()
        auth = self.load()
        self.assertIsNone(auth.error_message)
        self.assertTrue(auth.check_auth(_extension_type("ChordLLM")))


class TestShapeAuthCheck(ShapeAuthTestCase):
    def setUp(self):
        super().setUp()
        self.load()

    def test_only_exact_true_enables_a_module(self):
        assert self.auth is not None
        self.assertTrue(self.auth.check_auth(_extension_type("ChordLLM")))
        self.assertTrue(self.auth.check_auth(_extension_type("Zion")))
        self.assertFalse(self.auth.check_auth(_extension_type("ChordML")))
        self.assertFalse(self.auth.check_auth(_extension_type("TSkin")))
        self.assertFalse(self.auth.check_auth(_extension_type("Braccio")))
        self.assertFalse(self.auth.check_auth(_extension_type("ROS2")))

    def test_unknown_and_wrong_case_names_are_denied(self):
        assert self.auth is not None
        self.assertFalse(self.auth.check_auth(_extension_type("unknown")))
        self.assertFalse(self.auth.check_auth(_extension_type("chordllm")))
        self.assertFalse(self.auth.check_auth(_extension_type("")))

    def test_modules_state_lists_only_registered_extensions(self):
        assert self.auth is not None
        for name in ("ChordLLM", "ChordML", "TSkin", "Braccio", "Zion", "ROS2"):
            self.register_extension(name)
        self.app.extensions["tactigon_shapes"] = object()

        state = self.auth.modules_state
        self.assertEqual(set(state), {"ChordLLM", "ChordML", "TSkin", "Braccio", "Zion", "ROS2"})
        self.assertTrue(state["ChordLLM"])
        self.assertTrue(state["Zion"])
        self.assertFalse(state["ChordML"])
        self.assertFalse(state["TSkin"])
        self.assertFalse(state["Braccio"])
        self.assertFalse(state["ROS2"])

    def test_modules_state_without_app_context_returns_empty(self):
        assert self.auth is not None
        self.register_extension("ChordLLM")
        self.ctx.pop()
        try:
            self.assertEqual(self.auth.modules_state, {})
        finally:
            self.ctx.push()


class TestShapeAuthTokenValidation(ShapeAuthTestCase):
    def test_token_signed_by_another_key_is_rejected(self):
        self.write_token(key=self.other_key)
        auth = self.load()
        self.assertDenied()
        assert auth.error_message is not None
        self.assertIn("signature", auth.error_message.lower())

    def test_missing_required_claim_is_rejected(self):
        for claim in ("exp", "iat", "jti", "module"):
            with self.subTest(claim=claim):
                self.write_token(drop=(claim,))
                self.load()
                self.assertDenied()

    def test_module_claim_must_be_an_object(self):
        for invalid in (["ChordLLM"], "ChordLLM", 1, None):
            with self.subTest(module=invalid):
                self.write_token(modules=invalid)
                self.load()
                self.assertDenied()

    def test_alg_none_is_rejected(self):
        now = int(time.time())
        token = jwt.encode(
            {"jti": "x", "iat": now, "exp": now + 3600, "module": {"ChordLLM": True}},
            None,
            algorithm="none",
        )
        self.write_raw_token(token)
        self.load()
        self.assertDenied()

    def test_hs256_is_rejected(self):
        now = int(time.time())
        token = jwt.encode(
            {"jti": "x", "iat": now, "exp": now + 3600, "module": {"ChordLLM": True}},
            "a-long-enough-shared-secret-for-hs256-tests",
            algorithm="HS256",
        )
        self.write_raw_token(token)
        self.load()
        self.assertDenied()

    def test_expired_token_stays_valid(self):
        # decisione di prodotto: licenza perpetua offline (verify_exp=False).
        # Se un giorno applicherai la scadenza, questo test va invertito.
        self.write_token(exp=int(time.time()) - 3600)
        auth = self.load()
        self.assertTrue(auth.check_auth(_extension_type("ChordLLM")))

    def test_iat_within_leeway_is_accepted(self):
        self.write_token(iat=int(time.time()) + 60)  # orologio del PC indietro di 1 minuto
        auth = self.load()
        self.assertTrue(auth.check_auth(_extension_type("ChordLLM")))

    def test_iat_far_in_the_future_is_rejected(self):
        self.write_token(iat=int(time.time()) + 3600)
        self.load()
        self.assertDenied()

    @unittest.expectedFailure
    def test_forged_token_with_matching_public_key_is_rejected(self):
        """Lacuna nota: la chiave pubblica viene letta dalla cartella dell'utente.

        Chi crea una propria coppia RSA, firma un token con tutti i moduli e mette il proprio
        .pem accanto al token supera la verifica. Il test passa (cioè 'fallisce come previsto')
        finché la chiave pubblica non viene incorporata nel codice (pinning).
        """
        (self.keys_path / "shape-public.pem").write_bytes(_public_pem(self.other_key))
        self.write_token(key=self.other_key)
        auth = self.load()
        self.assertFalse(auth.check_auth(_extension_type("ChordLLM")))


class TestUpdateExtensions(ShapeAuthTestCase):
    """Le estensioni vengono sempre create; la licenza aggiorna solo extension.disabled."""

    def test_extensions_are_always_instantiated_even_without_valid_license(self):
        self.write_raw_token("not-a-token")
        auth = self.load()
        chord = self.register_extension("ChordLLM")

        auth.update_extensions(self.app)
        self.assertIsInstance(chord, Extension)
        self.assertTrue(chord.disabled)

    def test_update_extensions_toggles_disabled_flag(self):
        auth = self.load()
        registered = {
            name: self.register_extension(name)
            for name in ("ChordLLM", "ChordML", "TSkin", "Braccio", "ROS2")
        }
        sentinel = object()
        self.app.extensions["tactigon_shapes"] = sentinel

        auth.update_extensions(self.app)

        self.assertFalse(registered["ChordLLM"].disabled)
        self.assertTrue(registered["ChordML"].disabled)
        self.assertTrue(registered["TSkin"].disabled)
        self.assertTrue(registered["Braccio"].disabled)
        self.assertTrue(registered["ROS2"].disabled)
        self.assertFalse(hasattr(sentinel, "disabled"))

    def test_update_extensions_uses_current_app_by_default(self):
        auth = self.load()
        braccio = self.register_extension("Braccio")

        auth.update_extensions()
        self.assertTrue(braccio.disabled)

    def test_uploading_and_deleting_keys_updates_existing_instances(self):
        (self.keys_path / "shape.key").unlink()
        auth = self.load()
        chord = self.register_extension("ChordLLM")

        auth.update_extensions(self.app)
        self.assertTrue(chord.disabled)

        self.write_token()
        auth.load()
        auth.update_extensions(self.app)
        self.assertFalse(chord.disabled)

        (self.keys_path / "shape.key").unlink()
        auth.load()
        auth.update_extensions(self.app)
        self.assertTrue(chord.disabled)


class TestExtensionClassNames(unittest.TestCase):
    def test_extension_classes_expose_valid_names(self):
        # import locali: caricano tutte le dipendenze (BLE, ROS...), così un problema
        # di ambiente fa fallire solo questo test e non l'intero file
        from tactigon_shapes.modules.braccio.extension import Braccio
        from tactigon_shapes.modules.chords.extension import ChordLLM, ChordML
        from tactigon_shapes.modules.file_manager.extension import FileManager
        from tactigon_shapes.modules.ironboy.extension import IronBoy
        from tactigon_shapes.modules.ollama.extension import Ollama
        from tactigon_shapes.modules.ros2.extension import ROS2
        from tactigon_shapes.modules.shape.extension import Shape
        from tactigon_shapes.modules.tskin.extension import TSkin
        from tactigon_shapes.modules.zion.extension import Zion

        classes = [TSkin, Braccio, Zion, ROS2, IronBoy, ChordLLM, ChordML, FileManager, Ollama, Shape]
        for cls in classes:
            with self.subTest(cls=cls):
                self.assertTrue(issubclass(cls, Extension))
                self.assertEqual(cls.name, cls.__name__)
        self.assertEqual(len({c.__name__ for c in classes}), len(classes))


if __name__ == "__main__":
    unittest.main()