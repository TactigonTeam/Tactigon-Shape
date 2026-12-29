import json
import time
import unittest
from unittest.mock import patch
from pathlib import Path
from tempfile import TemporaryDirectory

import jwt
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric import rsa
from flask import Flask

from tactigon_shapes.extensions.extension import Extension
from tactigon_shapes.extensions.extension_config import ExtensionConfig
from tactigon_shapes.modules.keys.extension import ShapeAuth
from tactigon_shapes.modules.keys.models import ShapeModuleNameEnum

BASE_PATH_TARGET = "tactigon_shapes.modules.keys.extension.BASE_PATH"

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

class ShapeAuthTestCase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.private_key = _new_key()
        cls.public_pem = _public_pem(cls.private_key)
        cls.other_key = _new_key()

    def setUp(self):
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
        ctx = self.app.app_context()
        ctx.push()
        self.addCleanup(ctx.pop)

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

    def load(self):
        if self.auth is None:
            self.auth = ShapeAuth(str(self.keys_path), self.app)
        else:
            self.auth.load()

    def assertDenied(self, module="ChordLLM"):
        self.assertFalse(self.auth.check_auth(module))
        self.assertIsNotNone(self.auth.error_message)


class TestShapeAuthLoading(ShapeAuthTestCase):
    def test_valid_license_loads_and_registers_extension(self):
        self.load()
        self.assertIs(self.app.extensions[ShapeAuth.__name__], self.auth)
        self.assertIsNone(self.auth.error_message)
        self.assertTrue(self.auth.check_auth("ChordLLM"))

    def test_without_init_app_everything_is_denied(self):
        for module in ShapeModuleNameEnum:
            self.assertFalse(self.auth.check_auth(module))

    def test_missing_token_file(self):
        (self.auth.keys_path / "shape.key").unlink()
        self.load()
        self.assertDenied()

    def test_missing_public_key_file(self):
        (self.auth.keys_path / "shape-public.pem").unlink()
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
        self.load()
        self.assertIsNone(self.auth.error_message)
        self.assertTrue(self.auth.check_auth("ChordLLM"))


class TestShapeAuthCheck(ShapeAuthTestCase):
    def setUp(self):
        super().setUp()
        self.load()

    def test_only_exact_true_enables_a_module(self):
        self.assertTrue(self.auth.check_auth("ChordLLM"))
        self.assertTrue(self.auth.check_auth("Zion"))
        self.assertFalse(self.auth.check_auth("ChordML"))  # "true" come stringa
        self.assertFalse(self.auth.check_auth("TSkin"))    # 1 non è True
        self.assertFalse(self.auth.check_auth("Braccio"))  # False esplicito
        self.assertFalse(self.auth.check_auth("ROS2"))     # assente nel token

    def test_accepts_enum_and_string(self):
        self.assertTrue(self.auth.check_auth(ShapeModuleNameEnum.CHORDS_LLM))
        self.assertTrue(self.auth.check_auth("ChordLLM"))

    def test_unknown_and_wrong_case_names_are_denied(self):
        self.assertFalse(self.auth.check_auth("unknown"))
        self.assertFalse(self.auth.check_auth("chordllm"))  # i nomi sono case-sensitive
        self.assertFalse(self.auth.check_auth(""))

    def test_modules_state_lists_every_module(self):
        state = self.auth.modules_state
        self.assertEqual(set(state), {m.value for m in ShapeModuleNameEnum})
        self.assertTrue(state["ChordLLM"])
        self.assertFalse(state["ChordML"])


class TestShapeAuthTokenValidation(ShapeAuthTestCase):
    def test_token_signed_by_another_key_is_rejected(self):
        self.write_token(key=self.other_key)
        self.load()
        self.assertDenied()
        self.assertIn("signature", self.auth.error_message.lower())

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
        self.load()
        self.assertTrue(self.auth.check_auth("ChordLLM"))

    def test_iat_within_leeway_is_accepted(self):
        self.write_token(iat=int(time.time()) + 60)  # orologio del PC indietro di 1 minuto
        self.load()
        self.assertTrue(self.auth.check_auth("ChordLLM"))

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
        (self.auth.keys_path / "shape-public.pem").write_bytes(_public_pem(self.other_key))
        self.write_token(key=self.other_key)
        self.load()
        self.assertFalse(self.auth.check_auth("ChordLLM"))


class TestExtensionGate(ShapeAuthTestCase):
    """Extension.__new__: senza permesso l'istanza non esiste (None) e __init__ non parte."""

    def setUp(self):
        super().setUp()
        self.load()

    def test_enabled_extension_is_created(self):
        class ChordLLM(Extension[ExtensionConfig]):
            def reset(self): ...
            def get_shape_blocks(self): return {}

        self.assertIsInstance(ChordLLM(), ChordLLM)

    def test_disabled_extension_returns_none(self):
        class Braccio(Extension[ExtensionConfig]):  # presente nel token ma False
            def reset(self): ...
            def get_shape_blocks(self): return {}

        self.assertIsNone(Braccio())

    def test_extension_not_in_enum_returns_none(self):
        class NotAModule(Extension[ExtensionConfig]):
            def reset(self): ...
            def get_shape_blocks(self): return {}

        self.assertIsNone(NotAModule())

    def test_everything_is_denied_without_a_valid_license(self):
        self.write_raw_token("not-a-token")
        self.load()

        class ChordLLM(Extension[ExtensionConfig]):
            def reset(self): ...
            def get_shape_blocks(self): return {}

        self.assertIsNone(ChordLLM())


class TestExtensionClassNames(unittest.TestCase):
    def test_class_names_match_enum_values(self):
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
        self.assertEqual({c.__name__ for c in classes}, {m.value for m in ShapeModuleNameEnum})


if __name__ == "__main__":
    unittest.main()
