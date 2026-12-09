
import jwt

with open("shape-private.pem") as f:
    private_key = f.read()

with open("config/keys/shape-public.pem") as f:
    public_key = f.read()

payload = {"test": "signature"}

token = jwt.encode(
    payload,
    private_key,
    algorithm="RS256"
)

print("Generated token:")
print(token)

decoded = jwt.decode(
    token,
    public_key,
    algorithms=["RS256"]
)

print("Signature verification successful!")
print(decoded)
