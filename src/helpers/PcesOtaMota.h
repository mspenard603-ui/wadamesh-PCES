#pragma once

// Reading and checking a `.mota` firmware container before it is sent to a PCES repeater.
//
// The container is read from storage piece by piece, so it never has to fit in RAM. Every check of
// the sender spec (PCES-Firmware docs/pces/ota-sender.md, section 1) is made here, once, before
// anything goes on air: the sizes, the hash algorithm, the block geometry, every leaf against its
// block, the merkle root against the leaves, the approval field, the codec against the flags, a
// full image's hash, and the signature when there is one.
//
// Plain C++ with no Arduino or mesh includes, so it runs in the host tests too.

#include <stdint.h>
#include <stddef.h>

namespace pces_ota {

// Container framing (all integers little-endian):
//   "mOTA" | total u32 | manifest 197 | leaves (4 per block) | payload | "vk496"
static const uint32_t MOTA_MAGIC_LEN = 4;
static const uint32_t MOTA_HEADER_LEN = 8;
static const uint32_t MOTA_TRAILER_LEN = 5;
static const uint32_t MOTA_MANIFEST_LEN = 197;
static const uint32_t MOTA_SIGNED_LEN = 129;
static const uint32_t MOTA_LEAF_LEN = 4;
static const uint32_t MOTA_MID_LEN = 4;
static const uint32_t MOTA_BASE_HASH_LEN = 8;
static const uint32_t MOTA_HW_ID_LEN = 32;

// Manifest field offsets, from the start of the manifest.
static const uint32_t MF_FORMAT_VER = 0;
static const uint32_t MF_FLAGS = 1;
static const uint32_t MF_HASH_ALGO = 2;
static const uint32_t MF_TARGET_ID = 3;
static const uint32_t MF_FW_VERSION = 7;
static const uint32_t MF_IMAGE_SIZE = 11;
static const uint32_t MF_PAYLOAD_SIZE = 15;
static const uint32_t MF_BLOCK_SIZE_LOG2 = 19;
static const uint32_t MF_MERKLE_ROOT = 20;
static const uint32_t MF_IMAGE_HASH = 24;
static const uint32_t MF_CODEC = 56;
static const uint32_t MF_HW_ID = 57;
static const uint32_t MF_BASE_HASH = 89;
static const uint32_t MF_SIGNER = 97;
static const uint32_t MF_SIGNATURE = 129;
static const uint32_t MF_APPROVAL = 193;

static const uint8_t MOTA_FORMAT_VER = 2;
static const uint8_t MOTA_HASH_SHA256 = 0x12;
static const uint8_t MOTA_FLAG_FULL = 0x01;
static const uint8_t MOTA_FLAG_SIGNED = 0x02;

static const uint8_t MOTA_CODEC_FULL = 0;
static const uint8_t MOTA_CODEC_DETOOLS_SEQUENTIAL = 1;
static const uint8_t MOTA_CODEC_DETOOLS_INPLACE = 2;
// A detools sequential patch compressed with LZMA (ESP32, PCES v1.1.3 and later). The sender sends
// its blocks as they are, as for any codec; a repeater that can't apply it refuses the manifest.
static const uint8_t MOTA_CODEC_DETOOLS_SEQUENTIAL_LZMA = 3;

// Blocks of 128 to 1024 bytes (one to eight 128-byte fragments), at most 65535 of them.
static const uint8_t MOTA_MIN_BLOCK_LOG2 = 7;
static const uint8_t MOTA_MAX_BLOCK_LOG2 = 10;
static const uint32_t MOTA_MAX_BLOCK = 1024;
static const uint32_t MOTA_MAX_BLOCKS = 65535;

// Scratch space motaCheck needs: one block, or a run of leaves.
static const uint32_t MOTA_SCRATCH_LEN = MOTA_MAX_BLOCK;

// Where the container's bytes come from (a file on the SD card on the device, memory in a test).
class MotaSource {
public:
  virtual ~MotaSource() {}

  // The container's length in bytes.
  virtual uint32_t size() = 0;

  // Reads len bytes at offset into buf. Returns false if they could not all be read.
  virtual bool read(uint32_t offset, uint8_t* buf, uint32_t len) = 0;
};

// Verifies an Ed25519 signature: true when sig is pub's signature of msg.
typedef bool (*MotaSignatureVerifier)(const uint8_t* sig, const uint8_t* msg, size_t msg_len,
                                      const uint8_t* pub);

// What a checked container holds, as the sender uses it.
struct MotaInfo {
  uint32_t total;
  uint8_t manifest[MOTA_MANIFEST_LEN];
  uint8_t flags;
  uint8_t codec;
  uint32_t target_id;
  uint32_t fw_version;
  uint32_t image_size;
  uint32_t payload_size;
  uint32_t block_size;
  uint32_t block_count;
  uint8_t mid[MOTA_MID_LEN];
  uint8_t base_hash[MOTA_BASE_HASH_LEN];
  char hw_id[MOTA_HW_ID_LEN + 1];
  uint32_t leaves_offset;    // from the start of the container
  uint32_t payload_offset;

  bool isFull() const { return (flags & MOTA_FLAG_FULL) != 0; }
  bool isSigned() const { return (flags & MOTA_FLAG_SIGNED) != 0; }

  // Length of block i (the last block may be shorter).
  uint32_t blockLen(uint32_t i) const;

  // Number of 128-byte fragments in block i.
  uint32_t fragCount(uint32_t i) const;
};

enum MotaCheckResult : uint8_t {
  MOTA_OK = 0,
  MOTA_READ_ERROR,
  MOTA_TOO_SHORT,
  MOTA_BAD_MAGIC,
  MOTA_BAD_TOTAL,
  MOTA_BAD_TRAILER,
  MOTA_BAD_FORMAT,
  MOTA_BAD_HASH_ALGO,
  MOTA_BAD_BLOCK_SIZE,
  MOTA_BAD_SIZES,
  MOTA_TOO_MANY_BLOCKS,
  MOTA_LEAF_MISMATCH,
  MOTA_LEAF_ALL_ONES,
  MOTA_BAD_ROOT,
  MOTA_ALREADY_APPROVED,
  MOTA_BAD_CODEC,
  MOTA_FLAGS_CODEC_MISMATCH,
  MOTA_BAD_IMAGE_HASH,
  MOTA_NO_VERIFIER,
  MOTA_BAD_SIGNATURE,
};

// A short sentence for the operator.
const char* motaCheckText(MotaCheckResult r);

// Reads and checks the whole container. scratch must hold MOTA_SCRATCH_LEN bytes. verifier checks a
// signature; a signed container with no verifier is refused. On MOTA_OK, info describes it. On
// failure, bad_index is the block involved when there is one (a leaf mismatch), else 0.
MotaCheckResult motaCheck(MotaSource& src, MotaSignatureVerifier verifier, uint8_t* scratch,
                          MotaInfo& info, uint32_t& bad_index);

// Streaming merkle root over sha2-256:4 leaves: pairs hashed level by level, an odd last node
// promoted unchanged. Leaves are added one at a time in order; the stack holds at most one node per
// level, so 17 levels cover 65535 leaves.
class MerkleStream {
  static const int MAX_LEVELS = 20;
  uint8_t _node[MAX_LEVELS][MOTA_LEAF_LEN];
  uint8_t _level[MAX_LEVELS];
  int _depth;
  uint32_t _count;
public:
  MerkleStream();
  void add(const uint8_t leaf[MOTA_LEAF_LEN]);

  // The root of the leaves added so far. False if none were added.
  bool root(uint8_t out[MOTA_LEAF_LEN]) const;
};

// sha2-256 truncated to 4 bytes of a || b (b may be empty).
void mh4(uint8_t out[MOTA_LEAF_LEN], const uint8_t* a, size_t a_len, const uint8_t* b, size_t b_len);

// Formats a packed firmware version: vX.Y.Z-pces_vA.B.C when the top 4 bits are not 0 (4/6/6/4/6/6
// bits), else MeshCore's own MAJOR.MINOR.PATCH.PRE bytes as vM.m.p (with -PRE when not 0). Version 0
// is "unknown".
void formatFwVersion(uint32_t packed, char* out, size_t cap);

// Formats bytes as lower-case hex.
void formatHex(const uint8_t* bytes, size_t n, char* out, size_t cap);

}  // namespace pces_ota
