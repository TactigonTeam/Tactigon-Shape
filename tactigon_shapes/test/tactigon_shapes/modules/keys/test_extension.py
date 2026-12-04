import json
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import jwt
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric import rsa
from flask import Flask

from tactigon_shapes.modules.keys.extension import ShapeAuth, get_shape_auth


class TestShapeAuth(unittest.TestCase):
    def setUp(self):
        self.temp_dir = TemporaryDirectory()
        self.addCleanup(self.temp_dir.cleanup)
        self.root = Path(self.temp_dir.name)
        self.key_dir = self.root / "licenses"
        self.key_dir.mkdir()
        self.config_path = self.root / "config.json"
        self.app = Flask(__name__)
        self.app.config["SHAPE_AUTH_CONFIG"] = str(self.config_path)

        self.private_key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
        self.public_key_pem = self.private_key.public_key().public_bytes(
            serialization.Encoding.PEM,
            serialization.PublicFormat.SubjectPublicKeyInfo,
        )
        self._write_config(self.public_key_pem.decode("utf-8"))
        self._write_token({"ChordLLM": True, "ChordML": "true", "TSkin": 1})

        self.auth = ShapeAuth()
        self.auth.init_app(self.app)

    def _write_config(self, public_key: str):
        self.config_path.write_text(json.dumps({
            "keys_directory": "licenses",
            "public_key": public_key,
        }), encoding="utf-8")

    def _write_token(self, modules: dict, exp: int | None = None):
        now = int(time.time())
        token = jwt.encode({
            "jti": "test-license",
            "iat": now,
            "exp": exp if exp is not None else now + 3600,
            "module": modules,
        }, self.private_key, algorithm="RS256")
        for token_file in self.key_dir.glob("*.key"):
            token_file.unlink()
        (self.key_dir / "shape-test.key").write_text(token, encoding="utf-8")

    def test_check_auth_only_enables_exact_true_claims(self):
        self.assertIs(ShapeAuth(), self.auth)
        self.assertIs(self.app.extensions[ShapeAuth.__name__], self.auth)
        self.assertIs(get_shape_auth(self.app), self.auth)
        self.assertTrue(self.auth.check_auth("ChordLLM"))
        self.assertFalse(self.auth.check_auth("chordml"))
        self.assertFalse(self.auth.check_auth("TSkin"))
        self.assertFalse(self.auth.check_auth("unknown"))

    def test_expired_license_disables_every_module(self):
        self._write_token({"Shape": True}, exp=int(time.time()) - 3600)
        self.auth.init_app(self.app)
        self.assertFalse(self.auth.check_auth("Shape"))
        self.assertEqual(self.auth.error_message, "The Shape license has expired.")

    def test_invalid_signature_fails_closed_with_clear_error(self):
        other_key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
        now = int(time.time())
        token = jwt.encode({
            "jti": "test-license",
            "iat": now,
            "exp": now + 3600,
            "module": {"Shape": True},
        }, other_key, algorithm="RS256")
        (self.key_dir / "shape-test.key").write_text(token, encoding="utf-8")

        self.auth.init_app(self.app)
        self.assertFalse(self.auth.check_auth("Shape"))
        self.assertEqual(self.auth.error_message, "The Shape license signature is invalid.")

    def test_missing_trusted_key_fails_closed(self):
        self._write_config("")
        self.auth.init_app(self.app)
        self.assertFalse(self.auth.check_auth("ChordLLM"))

    def test_bundle_public_key_must_match_trusted_key(self):
        other_key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
        uploaded_key = other_key.public_key().public_bytes(
            serialization.Encoding.PEM,
            serialization.PublicFormat.SubjectPublicKeyInfo,
        )
        (self.key_dir / "shape-public.pem").write_bytes(uploaded_key)
        self.auth.init_app(self.app)
        self.assertFalse(self.auth.check_auth("ChordLLM"))

    def test_multiple_license_files_fail_closed(self):
        (self.key_dir / "second.key").write_text("not-a-token", encoding="utf-8")
        self.auth.init_app(self.app)
        self.assertFalse(self.auth.check_auth("ChordLLM"))
