// SPDX-License-Identifier: MIT
#if defined(OMNIGNC_TSAN_STANDALONE)
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#endif
#include <doctest/doctest.h>

#include <atomic>
#include <stdint.h>
#include <thread>

#include <etl/type_traits.h>

#include "core/seqlock.h"

using namespace omnignc::core;

namespace {

struct ImuSnapshot64 {
  uint64_t seq_id;
  uint32_t timestamp_us;
  int32_t gyro_raw[3];
  int32_t accel_raw[3];
  uint32_t words[5];
  uint64_t checksum;
};

static_assert(sizeof(ImuSnapshot64) == 64u, "ImuSnapshot64 must be 64 bytes");
static_assert(etl::is_trivially_default_constructible<Seqlock<ImuSnapshot64>>::value,
              "Seqlock must remain trivially default constructible");

ImuSnapshot64 make_snapshot(uint64_t idx) {
  ImuSnapshot64 s{};
  s.seq_id = idx;
  s.timestamp_us = static_cast<uint32_t>(idx * 100u);
  s.gyro_raw[0] = static_cast<int32_t>(idx * 3u);
  s.gyro_raw[1] = -static_cast<int32_t>(idx * 5u);
  s.gyro_raw[2] = static_cast<int32_t>(idx * 7u);
  s.accel_raw[0] = static_cast<int32_t>(idx ^ 0x55AA55AAu);
  s.accel_raw[1] = static_cast<int32_t>(idx ^ 0xA5A5A5A5u);
  s.accel_raw[2] = static_cast<int32_t>(16384u + (idx & 0xFFu));
  for (uint32_t i = 0u; i < 5u; ++i) {
    s.words[i] = static_cast<uint32_t>((idx * 31u) + i);
  }
  s.checksum = idx ^ 0x9E3779B97F4A7C15ull;
  return s;
}

bool snapshot_is_consistent(const ImuSnapshot64& s) {
  const ImuSnapshot64 expected = make_snapshot(s.seq_id);
  return (__builtin_memcmp(&s, &expected, sizeof(ImuSnapshot64)) == 0);
}

}  // namespace

TEST_CASE("seqlock: deterministic single-thread publish, mid-write rejection, and bounded retry") {
  Seqlock<ImuSnapshot64> lock{};
  lock.reset();
  CHECK(lock.sequence() == 0u);

  ImuSnapshot64 out{};
  CHECK(lock.try_read(out));
  CHECK(out.seq_id == 0u);

  const ImuSnapshot64 s1 = make_snapshot(42u);
  lock.publish(s1);
  CHECK(lock.sequence() == 2u);
  CHECK(lock.read_latest(out, 4u));
  CHECK(snapshot_is_consistent(out));
  CHECK(out.seq_id == 42u);

  // Mid-write (odd sequence) must deterministically reject try_read and bounded read_latest.
  lock.begin_write();
  CHECK((lock.sequence() & 1u) == 1u);
  ImuSnapshot64 untouched = make_snapshot(7u);
  CHECK_FALSE(lock.try_read(untouched));
  CHECK(untouched.seq_id == 7u);
  CHECK_FALSE(lock.read_latest(untouched, 3u));
  CHECK(untouched.seq_id == 7u);

  lock.write_payload(make_snapshot(99u));
  lock.end_write();
  CHECK(lock.sequence() == 4u);
  CHECK(lock.read_latest(out, 2u));
  CHECK(snapshot_is_consistent(out));
  CHECK(out.seq_id == 99u);
}

TEST_CASE("seqlock: T1-SEQ-01 concurrent 64-byte writer/readers reject torn reads under TSan") {
  Seqlock<ImuSnapshot64> mailbox{};
  mailbox.reset();
  mailbox.publish(make_snapshot(1u));

  std::atomic<bool> writer_done{false};
  std::atomic<uint64_t> torn_count{0u};
  std::atomic<uint64_t> valid_reads{0u};

  constexpr uint64_t kIterations = 30000u;

  std::thread writer([&]() {
    for (uint64_t i = 2u; i <= kIterations; ++i) {
      mailbox.publish(make_snapshot(i));
    }
    writer_done.store(true, std::memory_order_release);
  });

  auto reader_fn = [&]() {
    uint64_t last_seen = 0u;
    uint64_t local_valid = 0u;
    while (!writer_done.load(std::memory_order_acquire) || (local_valid < 16u)) {
      ImuSnapshot64 snap{};
      if (mailbox.try_read(snap)) {
        if (!snapshot_is_consistent(snap) || (snap.seq_id < last_seen)) {
          torn_count.fetch_add(1u, std::memory_order_relaxed);
        }
        last_seen = snap.seq_id;
        ++local_valid;
      }
      if (writer_done.load(std::memory_order_acquire) && (local_valid >= 16u)) {
        break;
      }
    }
    valid_reads.fetch_add(local_valid, std::memory_order_relaxed);
  };

  std::thread reader1(reader_fn);
  std::thread reader2(reader_fn);

  writer.join();
  reader1.join();
  reader2.join();

  CHECK(torn_count.load() == 0u);
  CHECK(valid_reads.load() >= 32u);

  ImuSnapshot64 final_snap{};
  REQUIRE(mailbox.read_latest(final_snap, 4u));
  CHECK(snapshot_is_consistent(final_snap));
  CHECK(final_snap.seq_id == kIterations);
}
