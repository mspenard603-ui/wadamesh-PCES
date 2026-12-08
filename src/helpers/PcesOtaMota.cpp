#include "PcesOtaMota.h"

#include <string.h>
#include <stdio.h>
#include <SHA256.h>

namespace pces_ota {

namespace {

const uint8_t MAGIC[MOTA_MAGIC_LEN] = { 'm', 'O', 'T', 'A' };
const uint8_t TRAILER[MOTA_TRAILER_LEN] = { 'v', 'k', '4', '9', '6' };
const uint8_t APPROVAL_NOT[4] = { 0xFF, 0xFF, 0xFF, 0xFF };
const uint32_t IMAGE_HASH_LEN = 32;
const uint32_t FRAGMENT_LEN = 128;

// Leaves are read from the file in runs of this many (they fit in the scratch buffer).
const uint32_t LEAVES_PER_READ = MOTA_SCRATCH_LEN / MOTA_LEAF_LEN;

uint32_t readU32(const uint8_t* p) {
  uint32_t v = p[0];
  v |= (uint32_t)p[1] << 8;
  v |= (uint32_t)p[2] << 16;
  v |= (uint32_t)p[3] << 24;
  return v;
}

bool isAllOnes(const uint8_t* leaf) {
  return memcmp(leaf, APPROVAL_NOT, MOTA_LEAF_LEN) == 0;
}

}  // namespace

void mh4(uint8_t out[MOTA_LEAF_LEN], const uint8_t* a, size_t a_len, const uint8_t* b, size_t b_len) {
  SHA256 sha;
  sha.update(a, a_len);
  if (b != NULL && b_len > 0) {
    sha.update(b, b_len);
  }
  sha.finalize(out, MOTA_LEAF_LEN);
}

uint32_t MotaInfo::blockLen(uint32_t i) const {
  uint32_t start = i * block_size;
  if (start >= payload_size) {
    return 0;
  }
  uint32_t left = payload_size - start;
  if (left < block_size) {
    return left;
  }
  return block_size;
}

uint32_t MotaInfo::fragCount(uint32_t i) const {
  return (blockLen(i) + FRAGMENT_LEN - 1) / FRAGMENT_LEN;
}

MerkleStream::MerkleStream() : _depth(0), _count(0) {
}

void MerkleStream::add(const uint8_t leaf[MOTA_LEAF_LEN]) {
  // Push the leaf at level 0, then combine while the two top nodes are on the same level: that is
  // a pair complete at that level. Nodes left over at the end are the odd last nodes of their
  // levels, combined from the right by root().
  if (_depth >= MAX_LEVELS) {
    return;
  }
  memcpy(_node[_depth], leaf, MOTA_LEAF_LEN);
  _level[_depth] = 0;
  _depth++;
  _count++;
  while (_depth >= 2 && _level[_depth - 1] == _level[_depth - 2]) {
    uint8_t parent[MOTA_LEAF_LEN];
    mh4(parent, _node[_depth - 2], MOTA_LEAF_LEN, _node[_depth - 1], MOTA_LEAF_LEN);
    _depth--;
    memcpy(_node[_depth - 1], parent, MOTA_LEAF_LEN);
    _level[_depth - 1]++;
  }
}

bool MerkleStream::root(uint8_t out[MOTA_LEAF_LEN]) const {
  if (_depth == 0) {
    return false;
  }
  // The rightmost node is promoted unchanged until it meets a left neighbour on its level; the
  // stack's levels strictly decrease to the right, so folding from the right gives the same tree
  // as hashing level by level.
  uint8_t right[MOTA_LEAF_LEN];
  memcpy(right, _node[_depth - 1], MOTA_LEAF_LEN);
  for (int k = _depth - 2; k >= 0; k--) {
    uint8_t parent[MOTA_LEAF_LEN];
    mh4(parent, _node[k], MOTA_LEAF_LEN, right, MOTA_LEAF_LEN);
    memcpy(right, parent, MOTA_LEAF_LEN);
  }
  memcpy(out, right, MOTA_LEAF_LEN);
  return true;
}

const char* motaCheckText(MotaCheckResult r) {
  switch (r) {
    case MOTA_OK: return "The file checks out.";
    case MOTA_READ_ERROR: return "The file could not be read.";
    case MOTA_TOO_SHORT: return "The file is too short to be a .mota.";
    case MOTA_BAD_MAGIC: return "The file does not start with mOTA: not a .mota.";
    case MOTA_BAD_TOTAL: return "The length inside the file differs from the file's length.";
    case MOTA_BAD_TRAILER: return "The file does not end with vk496: cut short or damaged.";
    case MOTA_BAD_FORMAT: return "The manifest format is not version 2.";
    case MOTA_BAD_HASH_ALGO: return "The hash algorithm is not sha2-256.";
    case MOTA_BAD_BLOCK_SIZE: return "The block size is not 128 to 1024 bytes.";
    case MOTA_BAD_SIZES: return "The sizes in the file do not add up.";
    case MOTA_TOO_MANY_BLOCKS: return "The file has more than 65535 blocks.";
    case MOTA_LEAF_MISMATCH: return "A block does not match its leaf: the file is damaged.";
    case MOTA_LEAF_ALL_ONES: return "A leaf is FFFFFFFF, which a repeater reads as missing: rebuild the image.";
    case MOTA_BAD_ROOT: return "The leaves do not give the manifest's merkle root.";
    case MOTA_ALREADY_APPROVED: return "The approval field is set: not a distributed .mota.";
    case MOTA_BAD_CODEC: return "Unknown codec.";
    case MOTA_FLAGS_CODEC_MISMATCH: return "The full-image flag disagrees with the codec.";
    case MOTA_BAD_IMAGE_HASH: return "The full image does not match its image hash.";
    case MOTA_NO_VERIFIER: return "The file is signed and the signature cannot be checked here.";
    case MOTA_BAD_SIGNATURE: return "The signature does not verify.";
  }
  return "Unknown check result.";
}

MotaCheckResult motaCheck(MotaSource& src, MotaSignatureVerifier verifier, uint8_t* scratch,
                          MotaInfo& info, uint32_t& bad_index) {
  bad_index = 0;
  memset(&info, 0, sizeof(info));

  uint32_t file_len = src.size();
  uint32_t min_len = MOTA_HEADER_LEN + MOTA_MANIFEST_LEN + MOTA_TRAILER_LEN;
  if (file_len < min_len) {
    return MOTA_TOO_SHORT;
  }

  // Header, trailer and manifest.
  uint8_t header[MOTA_HEADER_LEN];
  if (!src.read(0, header, MOTA_HEADER_LEN)) {
    return MOTA_READ_ERROR;
  }
  if (memcmp(header, MAGIC, MOTA_MAGIC_LEN) != 0) {
    return MOTA_BAD_MAGIC;
  }
  info.total = readU32(&header[MOTA_MAGIC_LEN]);
  if (info.total != file_len) {
    return MOTA_BAD_TOTAL;
  }
  uint8_t trailer[MOTA_TRAILER_LEN];
  if (!src.read(file_len - MOTA_TRAILER_LEN, trailer, MOTA_TRAILER_LEN)) {
    return MOTA_READ_ERROR;
  }
  if (memcmp(trailer, TRAILER, MOTA_TRAILER_LEN) != 0) {
    return MOTA_BAD_TRAILER;
  }
  if (!src.read(MOTA_HEADER_LEN, info.manifest, MOTA_MANIFEST_LEN)) {
    return MOTA_READ_ERROR;
  }
  const uint8_t* mf = info.manifest;
  if (mf[MF_FORMAT_VER] != MOTA_FORMAT_VER) {
    return MOTA_BAD_FORMAT;
  }
  if (mf[MF_HASH_ALGO] != MOTA_HASH_SHA256) {
    return MOTA_BAD_HASH_ALGO;
  }
  info.flags = mf[MF_FLAGS];
  info.codec = mf[MF_CODEC];
  info.target_id = readU32(&mf[MF_TARGET_ID]);
  info.fw_version = readU32(&mf[MF_FW_VERSION]);
  info.image_size = readU32(&mf[MF_IMAGE_SIZE]);
  info.payload_size = readU32(&mf[MF_PAYLOAD_SIZE]);
  memcpy(info.mid, &mf[MF_MERKLE_ROOT], MOTA_MID_LEN);
  memcpy(info.base_hash, &mf[MF_BASE_HASH], MOTA_BASE_HASH_LEN);
  memcpy(info.hw_id, &mf[MF_HW_ID], MOTA_HW_ID_LEN);
  info.hw_id[MOTA_HW_ID_LEN] = 0;

  uint8_t block_log2 = mf[MF_BLOCK_SIZE_LOG2];
  if (block_log2 < MOTA_MIN_BLOCK_LOG2 || block_log2 > MOTA_MAX_BLOCK_LOG2) {
    return MOTA_BAD_BLOCK_SIZE;
  }
  info.block_size = 1u << block_log2;
  if (info.payload_size == 0) {
    return MOTA_BAD_SIZES;
  }
  uint32_t blocks = (info.payload_size + info.block_size - 1) / info.block_size;
  if (blocks > MOTA_MAX_BLOCKS) {
    return MOTA_TOO_MANY_BLOCKS;
  }
  info.block_count = blocks;
  info.leaves_offset = MOTA_HEADER_LEN + MOTA_MANIFEST_LEN;
  info.payload_offset = info.leaves_offset + blocks * MOTA_LEAF_LEN;
  uint64_t expected = (uint64_t)info.payload_offset + info.payload_size + MOTA_TRAILER_LEN;
  if (expected != file_len) {
    return MOTA_BAD_SIZES;
  }

  if (memcmp(&mf[MF_APPROVAL], APPROVAL_NOT, sizeof(APPROVAL_NOT)) != 0) {
    return MOTA_ALREADY_APPROVED;
  }
  if (info.codec > MOTA_CODEC_DETOOLS_SEQUENTIAL_LZMA) {
    return MOTA_BAD_CODEC;
  }
  bool full_flag = info.isFull();
  bool full_codec = info.codec == MOTA_CODEC_FULL;
  if (full_flag != full_codec) {
    return MOTA_FLAGS_CODEC_MISMATCH;
  }

  // The leaves: none FFFFFFFF, and together they give the merkle root.
  MerkleStream tree;
  for (uint32_t first = 0; first < blocks; first += LEAVES_PER_READ) {
    uint32_t n = blocks - first;
    if (n > LEAVES_PER_READ) {
      n = LEAVES_PER_READ;
    }
    if (!src.read(info.leaves_offset + first * MOTA_LEAF_LEN, scratch, n * MOTA_LEAF_LEN)) {
      return MOTA_READ_ERROR;
    }
    for (uint32_t k = 0; k < n; k++) {
      const uint8_t* leaf = &scratch[k * MOTA_LEAF_LEN];
      if (isAllOnes(leaf)) {
        bad_index = first + k;
        return MOTA_LEAF_ALL_ONES;
      }
      tree.add(leaf);
    }
  }
  uint8_t root[MOTA_LEAF_LEN];
  tree.root(root);
  if (memcmp(root, info.mid, MOTA_MID_LEN) != 0) {
    return MOTA_BAD_ROOT;
  }

  // Every block against its leaf; a full image's payload against image_hash on the way.
  SHA256 image_sha;
  for (uint32_t b = 0; b < blocks; b++) {
    uint32_t len = info.blockLen(b);
    if (!src.read(info.payload_offset + b * info.block_size, scratch, len)) {
      return MOTA_READ_ERROR;
    }
    if (full_flag) {
      image_sha.update(scratch, len);
    }
    uint8_t got[MOTA_LEAF_LEN];
    mh4(got, scratch, len, NULL, 0);
    uint8_t stored[MOTA_LEAF_LEN];
    if (!src.read(info.leaves_offset + b * MOTA_LEAF_LEN, stored, MOTA_LEAF_LEN)) {
      return MOTA_READ_ERROR;
    }
    if (memcmp(got, stored, MOTA_LEAF_LEN) != 0) {
      bad_index = b;
      return MOTA_LEAF_MISMATCH;
    }
  }
  if (full_flag) {
    uint8_t image_hash[IMAGE_HASH_LEN];
    image_sha.finalize(image_hash, IMAGE_HASH_LEN);
    if (memcmp(image_hash, &mf[MF_IMAGE_HASH], IMAGE_HASH_LEN) != 0) {
      return MOTA_BAD_IMAGE_HASH;
    }
  }

  if (info.isSigned()) {
    if (verifier == NULL) {
      return MOTA_NO_VERIFIER;
    }
    bool ok = verifier(&mf[MF_SIGNATURE], mf, MOTA_SIGNED_LEN, &mf[MF_SIGNER]);
    if (!ok) {
      return MOTA_BAD_SIGNATURE;
    }
  }
  return MOTA_OK;
}

void formatFwVersion(uint32_t packed, char* out, size_t cap) {
  if (cap == 0) {
    return;
  }
  if (packed == 0) {
    snprintf(out, cap, "unknown");
    return;
  }
  uint32_t top = packed >> 28;
  if (top != 0) {
    // PCES layout: X 4 | Y 6 | Z 6 | A 4 | B 6 | C 6 bits, from the top.
    unsigned x = (packed >> 28) & 0x0F;
    unsigned y = (packed >> 22) & 0x3F;
    unsigned z = (packed >> 16) & 0x3F;
    unsigned a = (packed >> 12) & 0x0F;
    unsigned b = (packed >> 6) & 0x3F;
    unsigned c = packed & 0x3F;
    snprintf(out, cap, "v%u.%u.%u-pces_v%u.%u.%u", x, y, z, a, b, c);
    return;
  }
  unsigned major = (packed >> 24) & 0xFF;
  unsigned minor = (packed >> 16) & 0xFF;
  unsigned patch = (packed >> 8) & 0xFF;
  unsigned pre = packed & 0xFF;
  if (pre != 0) {
    snprintf(out, cap, "v%u.%u.%u-%u", major, minor, patch, pre);
  } else {
    snprintf(out, cap, "v%u.%u.%u", major, minor, patch);
  }
}

void formatHex(const uint8_t* bytes, size_t n, char* out, size_t cap) {
  static const char DIGITS[] = "0123456789abcdef";
  if (cap == 0) {
    return;
  }
  size_t pos = 0;
  for (size_t i = 0; i < n; i++) {
    if (pos + 2 >= cap) {
      break;
    }
    out[pos] = DIGITS[bytes[i] >> 4];
    out[pos + 1] = DIGITS[bytes[i] & 0x0F];
    pos += 2;
  }
  out[pos] = 0;
}

}  // namespace pces_ota
