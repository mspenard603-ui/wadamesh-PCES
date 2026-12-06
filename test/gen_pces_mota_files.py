"""Make .mota files with PCES-Firmware's own motalib/make_delta, plus tampered copies.

Writes <out>/<name>.mota and <out>/expected.txt: "<name> <expected result> <base hash hex or ->".
test_pces_ota_sender reads that directory when it is given as its argument: it checks every file
and sends each valid one through the simulated repeater.

    PCES=../pces-fw python3 test/gen_pces_mota_files.py /tmp/motas   # needs detools, cryptography
    /tmp/test_pces_ota_sender /tmp/motas
"""
import os
import random
import sys
from pathlib import Path

sys.path.insert(0, os.path.join(os.environ.get("PCES", "../pces-fw"), "tools/mota"))
import motalib  # noqa: E402
import make_delta  # noqa: E402
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey  # noqa: E402

out = Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=True)
TARGET = 0x11223344
HW = "Heltec_V4"
rng = random.Random(42)

def firmware(size, seed):
    r = random.Random(seed)
    # Code-like: repeated short words, so a delta between versions is small.
    words = [bytes(r.randrange(256) for _ in range(4)) for _ in range(300)]
    body = bytearray()
    while len(body) < size:
        body += r.choice(words)
    return bytes(body[:size])

def ident(ver):
    return motalib.FwIdent(fw_version=ver, target_id=TARGET, hw_id=HW)

V_OLD = motalib.pack_version("1.12.0")
V_NEW = motalib.pack_version("1.13.0")

old_body = firmware(180_000, 1)
new_body = bytearray(old_body)
for _ in range(600):  # scattered edits and an insertion
    p = rng.randrange(len(new_body) - 64)
    new_body[p:p + 16] = bytes(rng.randrange(256) for _ in range(16))
new_body[90_000:90_000] = bytes(rng.randrange(256) for _ in range(3000))
old_img, old_h8 = motalib.ensure_endf(old_body, ident(V_OLD))
new_img, new_h8 = motalib.ensure_endf(bytes(new_body), ident(V_NEW))

expected = []

def write(name, blob, result, base):
    (out / f"{name}.mota").write_bytes(blob)
    expected.append(f"{name} {result} {base.hex() if base else '-'}")

def container(payload, codec, full, base=None, signer=None, image=None, bs=1024):
    m = motalib.build_manifest(target_id=TARGET, fw_version=V_NEW, image_size=len(image),
                               payload=payload, block_size=bs, image_hash=motalib.sha256(image),
                               codec_id=codec, is_full=full, base_hash=base, sign_priv=signer, hw_id=HW)
    blob = motalib.build_container(m, payload)
    problems = motalib.verify(motalib.parse_container(blob),
                              expect_pub=signer.public_key().public_bytes_raw() if signer else None)
    assert not problems, problems
    return blob

# A real detools in-place delta, made and checked the way make_delta.py does.
patch = make_delta.make_patch(old_img, new_img)
assert make_delta.apply_patch(old_img, patch) == new_img
delta = container(patch, motalib.CODEC_DETOOLS_INPLACE, False, base=old_h8, image=new_img)
write("delta_inplace", delta, "MOTA_OK", old_h8)
print(f"delta: {len(patch)} B payload, {motalib.block_count(len(patch), 1024)} blocks")

# Full images, unsigned and signed, odd and exact block counts, other block sizes.
write("full", container(new_img, motalib.CODEC_FULL, True, image=new_img), "MOTA_OK", None)
key = Ed25519PrivateKey.from_private_bytes(bytes(range(32)))
signed = container(new_img, motalib.CODEC_FULL, True, signer=key, image=new_img)
write("full_signed", signed, "MOTA_OK", None)
exact = new_img[:64 * 1024]
write("full_exact", container(exact, motalib.CODEC_FULL, True, image=exact), "MOTA_OK", None)
one = new_img[:700]
write("full_one_block", container(one, motalib.CODEC_FULL, True, image=one), "MOTA_OK", None)
small = new_img[:9000]
write("full_bs256", container(small, motalib.CODEC_FULL, True, image=small, bs=256), "MOTA_OK", None)

# Tampered copies.
mf_off = 8
def tamper(blob, off, xor=0x01):
    b = bytearray(blob)
    b[off] ^= xor
    return bytes(b)
nleaves = motalib.block_count(len(patch), 1024)
payload_off = mf_off + 197 + 4 * nleaves
write("bad_payload_byte", tamper(delta, payload_off + 2000), "MOTA_LEAF_MISMATCH", old_h8)
write("bad_leaf", tamper(delta, mf_off + 197 + 4 * 3), "MOTA_BAD_ROOT", old_h8)
write("bad_trailer", tamper(delta, len(delta) - 1), "MOTA_BAD_TRAILER", old_h8)
write("bad_magic", tamper(delta, 0), "MOTA_BAD_MAGIC", old_h8)
approved = bytearray(delta)
approved[mf_off + 193:mf_off + 197] = b"\0\0\0\0"
write("approved", bytes(approved), "MOTA_ALREADY_APPROVED", old_h8)
write("bad_signature", tamper(signed, mf_off + 129 + 10), "MOTA_BAD_SIGNATURE", None)
write("truncated", delta[:-100], "MOTA_BAD_TOTAL", old_h8)
full_blob = container(new_img, motalib.CODEC_FULL, True, image=new_img)
write("full_bad_image_hash", tamper(full_blob, mf_off + 24 + 3), "MOTA_BAD_IMAGE_HASH", None)

(out / "expected.txt").write_text("\n".join(expected) + "\n")
print(f"{len(expected)} files")
