import json
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import PropertyMock, patch

import jwt
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric import rsa
from flask import Flask

from tactigon_shapes.modules.keys.extension import ShapeAuth, get_shape_auth
from tactigon_shapes.modules.keys.models import (
    CONFIG_FILE_NAME,
    AuthConfig,
    ShapeModule,
)


class TestShapeAuth(unittest.TestCase):
    def setUp(self):
        # Isola il singleton tra un test e l'altro
        ShapeAuth._instance = None
        self.addCleanup(self._reset_singleton)

        self.temp_dir = TemporaryDirectory()
        self.addCleanup(self.temp_dir.cleanup)
        self.key_dir = Path(self.temp_dir.name)
        self.config = AuthConfig.default()

        # Reindirizza ShapeAuth.keys_path alla cartella temporanea
        patcher = patch.object(
            ShapeAuth, "keys_path", new_callable=PropertyMock, return_value=self.key_dir
        )
        patcher.start()
        self.addCleanup(patcher.stop)

        self.app = Flask(__name__)

        # Genera coppia RSA di test e scrive shape-public.pem + shape.key
        self.private_key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
        self.public_key_pem = self.private_key.public_key().public_bytes(
            serialization.Encoding.PEM,
            serialization.PublicFormat.SubjectPublicKeyInfo,
        )
        self._write_public_key(self.public_key_pem)
        self._write_token({"ChordLLM": True, "ChordML": "true", "TSkin": 1})

        self.auth = ShapeAuth()
        self.auth.init_app(self.app)

    @staticmethod
    def _reset_singleton():
        ShapeAuth._instance = None

    def _write_public_key(self, pem_bytes: bytes, file_name: str | None = None):
        (self.key_dir / (file_name or self.config.public_key_file)).write_bytes(pem_bytes)

    def _write_token(self, modules: dict, private_key=None, file_name: str | None = None):
        now = int(time.time())
        token = jwt.encode(
            {
                "jti": "test-license",
                "iat": now,
                "exp": now + 3600,
                "module": modules,
            },
            private_key or self.private_key,
            algorithm=self.config.algorithm,
        )
        (self.key_dir / (file_name or self.config.jwt_file)).write_text(token, encoding="utf-8")

    def test_singleton_and_extension_registration(self):
        self.assertIs(ShapeAuth(), self.auth)
        self.assertIs(self.app.extensions[ShapeAuth.__name__], self.auth)
        with self.app.app_context():
            self.assertIs(get_shape_auth(), self.auth)

    def test_check_auth_only_enables_exact_true_claims(self):
        self.assertTrue(self.auth.check_auth("ChordLLM"))
        self.assertTrue(self.auth.check_auth(ShapeModule.CHORD_LLM))
        # Valori non booleani (es. "true", 1) e moduli sconosciuti devono essere False
        self.assertFalse(self.auth.check_auth("ChordML"))
        self.assertFalse(self.auth.check_auth("TSkin"))
        self.assertFalse(self.auth.check_auth("unknown"))
        self.assertIsNone(self.auth.error_message)

    def test_modules_state_returns_all_modules(self):
        state = self.auth.modules_state
        self.assertEqual(set(state.keys()), {m.value for m in ShapeModule})
        self.assertTrue(state[ShapeModule.CHORD_LLM.value])
        self.assertFalse(state[ShapeModule.TSKIN.value])

    def test_custom_config_json_overrides_defaults(self):
        (self.key_dir / CONFIG_FILE_NAME).write_text(
            json.dumps(
                {
                    "jwt_file": "custom.key",
                    "public_key_file": "custom.pem",
                    "algorithm": "RS256",
                    "leeway_seconds": 300,
                    "required_claims": [
                        "exp",
                        "iat",
                        "jti",
                        "module"
                    ]
                }
            ),
            encoding="utf-8",
        )
        self._write_public_key(self.public_key_pem, file_name="custom.pem")
        self._write_token({"ROS": True}, file_name="custom.key")

        self.auth.reload()
        self.assertTrue(self.auth.check_auth("ROS"))
        self.assertFalse(self.auth.check_auth("ChordLLM"))

    def test_invalid_config_json_fails_closed(self):
        (self.key_dir / CONFIG_FILE_NAME).write_text("{invalid-json", encoding="utf-8")

        self.auth.reload()
        self.assertFalse(self.auth.check_auth("ChordLLM"))
        self.assertIn("Invalid JSON", self.auth.error_message or "")

    def test_invalid_signature_fails_closed(self):
        other_key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
        self._write_token({"Shape": True}, private_key=other_key)

        self.auth.reload()
        self.assertFalse(self.auth.check_auth("Shape"))
        self.assertEqual(self.auth.error_message, "The Shape license signature is invalid.")

    def test_malformed_token_fails_closed(self):
        (self.key_dir / self.config.jwt_file).write_text("not-a-valid-jwt", encoding="utf-8")

        self.auth.reload()
        self.assertFalse(self.auth.check_auth("ChordLLM"))
        self.assertEqual(
            self.auth.error_message,
            "The Shape license file is malformed or missing required claims.",
        )

    def test_missing_files_fails_closed(self):
        (self.key_dir / self.config.jwt_file).unlink()

        self.auth.reload()
        self.assertFalse(self.auth.check_auth("ChordLLM"))
        self.assertEqual(
            self.auth.error_message,
            f"Shape license files not found in {self.key_dir}.",
        )


if __name__ == "__main__":
    unittest.main()