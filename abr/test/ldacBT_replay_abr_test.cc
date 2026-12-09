/*
 * SPDX-FileCopyrightText: The halogenOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include <gtest/gtest.h>
#include <ldacBT.h>
#include <ldacBT_replay_abr.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <random>
#include <set>
#include <utility>

namespace {

// Settings used by the Bluetooth stack: 48 kHz stereo, an encoder tick every 20 ms, an L2CAP MTU of
// 679 on 2-DH5 links and 1021 on 3-DH5 links, a send queue limit of 28 and 5 packets at L2CAP
// before the data path holds packets back.
constexpr int kSampleRate = 48000;
constexpr int kTickMs = 20;
constexpr int kMtu2Dh5 = 679;
constexpr int kMtu3Dh5 = 1021;
constexpr unsigned int kQueueLimit = 28;
constexpr unsigned int kLinkHoldPackets = 5;
constexpr unsigned int kWindowTicks = 500 / kTickMs;
constexpr int kTicksPerSecond = 1000 / kTickMs;
// Frame lengths of the rungs at MTU 679 in stereo between the lowest quality mode and 990 kbps.
constexpr int kMinFrmlen = 110;
constexpr int kTopFrmlen = 330;
const std::set<int> kRungs2Dh5 = {330, 220, 165, 132, 110};

struct EncoderHandle {
  HANDLE_LDAC_BT handle = ldacBT_get_handle();
  ~EncoderHandle() { ldacBT_free_handle(handle); }
};

struct ReplayAbrHandle {
  HANDLE_LDAC_REPLAY_ABR handle = ldac_replay_ABR_get_handle();
  ~ReplayAbrHandle() { ldac_replay_ABR_free_handle(handle); }
};

void InitEncoder(HANDLE_LDAC_BT encoder, int mtu, int sample_rate = kSampleRate,
                 int channel_mode = LDACBT_CHANNEL_MODE_STEREO) {
  ldacBT_close_handle(encoder);
  ASSERT_EQ(ldacBT_init_handle_encode(encoder, mtu, LDACBT_EQMID_SQ, channel_mode,
                                      LDACBT_SMPL_FMT_S16, sample_rate),
            0);
}

LDAC_REPLAY_ABR_TICK CleanTick(unsigned int frames) {
  return {.queue_packets = 0,
          .sent_packets = frames / 2,
          .link_holds = 0,
          .queue_overflows = 0,
          .data_path_drops = 0,
          .frames = frames,
          .queue_limit_packets = kQueueLimit};
}

// Runs the real encoder against a model of the Bluetooth send path. The encoder puts all packets of
// a tick into the send queue before the data path takes any. The queue overflows like the queue of
// the Bluetooth stack: it counts the encode calls made in this tick for the arriving packet. The
// data path hands packets to L2CAP until L2CAP has |kLinkHoldPackets|. The radio sends a given
// number of packets in each tick.
class SendPathModel {
public:
  SendPathModel(HANDLE_LDAC_BT encoder, HANDLE_LDAC_REPLAY_ABR abr, int sample_rate = kSampleRate)
      : encoder_(encoder), abr_(abr), sample_rate_(sample_rate) {}

  // Runs one encoder tick, with the radio able to send |radio_packets| packets in it. Returns the
  // frame length returned by ldac_replay_ABR_proc() for the tick.
  int RunTick(double radio_packets, unsigned int flag_enable = 1) {
    LDAC_REPLAY_ABR_TICK tick = pending_;
    tick.queue_packets = queue_;
    tick.queue_limit_packets = queue_limit_;
    pending_ = {};
    int frmlen = ldac_replay_ABR_proc(encoder_, abr_, &tick, flag_enable);
    EncodeTick();
    SendTick(radio_packets);
    max_queue_ = std::max(max_queue_, queue_);
    return frmlen;
  }

  unsigned int overflows() const { return overflows_; }
  unsigned int holds() const { return holds_; }
  unsigned int max_queue() const { return max_queue_; }
  void set_queue_limit(unsigned int limit) { queue_limit_ = limit; }

private:
  void EncodeTick() {
    unsigned int calls_in_packet = 0;
    samples_ += sample_rate_ * kTickMs / 1000;
    while (samples_ >= LDACBT_ENC_LSU) {
      samples_ -= LDACBT_ENC_LSU;
      int pcm_used = 0, stream_bytes = 0, frames = 0;
      ASSERT_EQ(ldacBT_encode(encoder_, pcm_.data(), &pcm_used, stream_.data(), &stream_bytes,
                              &frames),
                0);
      calls_in_packet++;
      if (stream_bytes > 0) {
        Enqueue(calls_in_packet);
        pending_.frames += static_cast<unsigned int>(frames);
        calls_in_packet = 0;
      }
    }
  }

  void Enqueue(unsigned int calls_in_packet) {
    if (queue_ + calls_in_packet > queue_limit_) {
      pending_.queue_overflows++;
      overflows_++;
      queue_ = 0;
    }
    queue_++;
  }

  void SendTick(double radio_packets) {
    radio_credit_ += radio_packets;
    bool progress = true;
    while (progress) {
      progress = false;
      while (queue_ > 0 && l2cap_ < kLinkHoldPackets) {
        queue_--;
        l2cap_++;
        pending_.sent_packets++;
        progress = true;
      }
      if (l2cap_ > 0 && radio_credit_ >= 1) {
        l2cap_--;
        radio_credit_ -= 1;
        progress = true;
      }
    }
    if (queue_ > 0 && l2cap_ >= kLinkHoldPackets) {
      pending_.link_holds++;
      holds_++;
    }
    radio_credit_ -= std::floor(radio_credit_);
  }

  HANDLE_LDAC_BT encoder_;
  HANDLE_LDAC_REPLAY_ABR abr_;
  int sample_rate_;
  std::array<int16_t, LDACBT_ENC_LSU * 2> pcm_{};
  std::array<unsigned char, LDACBT_MAX_NBYTES * 2> stream_{};
  LDAC_REPLAY_ABR_TICK pending_{};
  unsigned int queue_limit_ = kQueueLimit;
  unsigned int queue_ = 0;
  unsigned int l2cap_ = 0;
  unsigned int samples_ = 0;
  double radio_credit_ = 0;
  unsigned int overflows_ = 0;
  unsigned int holds_ = 0;
  unsigned int max_queue_ = 0;
};

// A deterministic two-state radio: it sends |good| packets per tick in the good state and |bad| in
// the bad state, and changes from good to bad with chance |good_to_bad| and back with chance
// |bad_to_good| at each tick.
class TwoStateRadio {
public:
  TwoStateRadio(double good, double bad, double good_to_bad, double bad_to_good)
      : good_(good), bad_(bad), good_to_bad_(good_to_bad), bad_to_good_(bad_to_good) {}
  double operator()() {
    double chance = static_cast<double>(engine_()) / std::mt19937::max();
    bad_state_ = bad_state_ ? chance >= bad_to_good_ : chance < good_to_bad_;
    return bad_state_ ? bad_ : good_;
  }

private:
  std::mt19937 engine_{1};
  double good_;
  double bad_;
  double good_to_bad_;
  double bad_to_good_;
  bool bad_state_ = false;
};

class ReplayAbrTest : public ::testing::Test {
protected:
  void SetUp() override {
    ASSERT_NE(encoder_.handle, nullptr);
    ASSERT_NE(abr_.handle, nullptr);
    InitEncoder(encoder_.handle, kMtu2Dh5);
    ASSERT_EQ(ldac_replay_ABR_init(abr_.handle, kWindowTicks, kLinkHoldPackets, kMinFrmlen,
                                   kTopFrmlen),
              0);
  }

  int Proc(const LDAC_REPLAY_ABR_TICK& tick, unsigned int flag_enable = 1) {
    return ldac_replay_ABR_proc(encoder_.handle, abr_.handle, &tick, flag_enable);
  }

  EncoderHandle encoder_;
  ReplayAbrHandle abr_;
};

TEST(LdacMaxFrmlenOfNfrmInPkt, GivesTheLongestFrameOfEachPacketRate) {
  EncoderHandle encoder;
  InitEncoder(encoder.handle, kMtu2Dh5);
  // 679 - 18 header bytes leave 661 bytes for frames.
  EXPECT_EQ(ldacBT_get_max_frmlen_of_nfrm_in_pkt(encoder.handle, 2), 330);
  EXPECT_EQ(ldacBT_get_max_frmlen_of_nfrm_in_pkt(encoder.handle, 3), 220);
  EXPECT_EQ(ldacBT_get_max_frmlen_of_nfrm_in_pkt(encoder.handle, 15), 44);
  EXPECT_EQ(ldacBT_get_max_frmlen_of_nfrm_in_pkt(encoder.handle, 1), -1);
  EXPECT_EQ(ldacBT_get_max_frmlen_of_nfrm_in_pkt(encoder.handle, 16), -1);
  // The longest frame LDAC supports in stereo, 512 bytes and its 3 header bytes, limits the result
  // for 2 frames per packet to 515 bytes.
  InitEncoder(encoder.handle, 2000);
  EXPECT_EQ(ldacBT_get_max_frmlen_of_nfrm_in_pkt(encoder.handle, 2), 515);
  EXPECT_EQ(ldacBT_get_max_frmlen_of_nfrm_in_pkt(nullptr, 2), -1);
}

TEST(LdacNfrmInPkt, FollowsTheFrameLength) {
  EncoderHandle encoder;
  InitEncoder(encoder.handle, kMtu2Dh5);
  EXPECT_EQ(ldacBT_get_nfrm_in_pkt_of_frmlen(encoder.handle, 330), 2);
  EXPECT_EQ(ldacBT_get_nfrm_in_pkt_of_frmlen(encoder.handle, 220), 3);
  EXPECT_EQ(ldacBT_get_nfrm_in_pkt_of_frmlen(encoder.handle, 165), 4);
  EXPECT_EQ(ldacBT_get_nfrm_in_pkt_of_frmlen(encoder.handle, 44), 15);
  // 661 bytes for frames hold one frame of 400 bytes, and LDAC supports no frame of 600 bytes.
  EXPECT_EQ(ldacBT_get_nfrm_in_pkt_of_frmlen(encoder.handle, 400), -1);
  EXPECT_EQ(ldacBT_get_nfrm_in_pkt_of_frmlen(encoder.handle, 600), -1);
  ASSERT_EQ(ldacBT_set_frmlen(encoder.handle, 165), 0);
  EXPECT_EQ(ldacBT_get_nfrm_in_tx_pkt(encoder.handle), 4);
  EXPECT_EQ(ldacBT_get_nfrm_in_tx_pkt(nullptr), -1);
  EXPECT_EQ(ldacBT_get_nfrm_in_pkt_of_frmlen(nullptr, 330), -1);
}

// A frame length puts as many frames into a packet as fit into the MTU, up to LDACBT_NFRM_TX_MAX,
// whichever of ldacBT_set_frmlen() and ldacBT_set_eqmid() sets it.
TEST(LdacNfrmInPkt, FollowsTheFrameLengthOfTheQualityModeAndTheMtu) {
  EncoderHandle encoder;
  InitEncoder(encoder.handle, kMtu2Dh5, kSampleRate, LDACBT_CHANNEL_MODE_MONO);
  // The mono frame of the high quality mode is 165 bytes, 4 of which fit into the 661 bytes.
  ASSERT_EQ(ldacBT_set_eqmid(encoder.handle, LDACBT_EQMID_HQ), 0);
  ASSERT_EQ(ldacBT_get_frmlen(encoder.handle), 165);
  EXPECT_EQ(ldacBT_get_nfrm_in_tx_pkt(encoder.handle), 4);
  // 1021 - 18 header bytes leave 1003 bytes, which hold 18 frames of 55 bytes.
  InitEncoder(encoder.handle, kMtu3Dh5, kSampleRate, LDACBT_CHANNEL_MODE_MONO);
  ASSERT_EQ(ldacBT_set_frmlen(encoder.handle, 55), 0);
  EXPECT_EQ(ldacBT_get_nfrm_in_tx_pkt(encoder.handle), LDACBT_NFRM_TX_MAX);
  ASSERT_EQ(ldacBT_set_eqmid(encoder.handle, LDACBT_EQMID_HQ), 0);
  EXPECT_EQ(ldacBT_get_nfrm_in_tx_pkt(encoder.handle), 6);
  ASSERT_EQ(ldacBT_set_eqmid(encoder.handle, LDACBT_EQMID_MQ), 0);
  ASSERT_EQ(ldacBT_get_frmlen(encoder.handle), 55);
  EXPECT_EQ(ldacBT_get_nfrm_in_tx_pkt(encoder.handle), LDACBT_NFRM_TX_MAX);
}

TEST(LdacEncodeCallsOfFrame, FollowsTheSamplingFrequency) {
  EncoderHandle encoder;
  for (auto [sample_rate, calls] : {std::pair{44100, 1}, std::pair{48000, 1}, std::pair{88200, 2},
                                    std::pair{96000, 2}}) {
    InitEncoder(encoder.handle, kMtu2Dh5, sample_rate);
    EXPECT_EQ(ldacBT_get_encode_calls_of_frame(encoder.handle), calls) << sample_rate;
  }
  EXPECT_EQ(ldacBT_get_encode_calls_of_frame(nullptr), -1);
}

TEST_F(ReplayAbrTest, RejectsInvalidSetup) {
  EXPECT_EQ(ldac_replay_ABR_init(abr_.handle, 0, kLinkHoldPackets, kMinFrmlen, kTopFrmlen), -1);
  EXPECT_EQ(ldac_replay_ABR_init(abr_.handle, LDAC_REPLAY_ABR_WINDOW_TICKS_MAX + 1,
                                 kLinkHoldPackets, kMinFrmlen, kTopFrmlen),
            -1);
  EXPECT_EQ(ldac_replay_ABR_init(abr_.handle, kWindowTicks, 0, kMinFrmlen, kTopFrmlen), -1);
  EXPECT_EQ(ldac_replay_ABR_init(abr_.handle, kWindowTicks, kLinkHoldPackets, 0, kTopFrmlen), -1);
  EXPECT_EQ(ldac_replay_ABR_init(abr_.handle, kWindowTicks, kLinkHoldPackets, 300, 200), -1);
  EXPECT_EQ(ldac_replay_ABR_set_frmlen_range(abr_.handle, 300, 200), -1);
  EXPECT_EQ(ldac_replay_ABR_init(nullptr, kWindowTicks, kLinkHoldPackets, kMinFrmlen, kTopFrmlen),
            -1);
  EXPECT_EQ(ldac_replay_ABR_reset(nullptr), -1);
  LDAC_REPLAY_ABR_TICK tick = CleanTick(8);
  EXPECT_EQ(ldac_replay_ABR_proc(nullptr, abr_.handle, &tick, 1), LDAC_REPLAY_ABR_E_ARGUMENT);
  EXPECT_EQ(ldac_replay_ABR_proc(encoder_.handle, abr_.handle, nullptr, 1),
            LDAC_REPLAY_ABR_E_ARGUMENT);
  ReplayAbrHandle uninitialized;
  EXPECT_EQ(ldac_replay_ABR_proc(encoder_.handle, uninitialized.handle, &tick, 1),
            LDAC_REPLAY_ABR_E_ARGUMENT);
  EncoderHandle closed;
  EXPECT_EQ(ldac_replay_ABR_proc(closed.handle, abr_.handle, &tick, 1), LDAC_REPLAY_ABR_E_ENCODER);
}

TEST_F(ReplayAbrTest, FailsWhenNoRungLiesInTheRange) {
  ASSERT_EQ(ldac_replay_ABR_set_frmlen_range(abr_.handle, 400, 500), 0);
  EXPECT_EQ(Proc(CleanTick(8)), LDAC_REPLAY_ABR_E_NO_RUNG);
  // Frame lengths below the shortest LDAC supports leave the encoder without an error.
  ASSERT_EQ(ldac_replay_ABR_set_frmlen_range(abr_.handle, 10, 20), 0);
  EXPECT_EQ(Proc(CleanTick(8)), LDAC_REPLAY_ABR_E_NO_RUNG);
  EXPECT_EQ(ldacBT_get_error_code(encoder_.handle), LDACBT_ERR_NONE);
}

TEST_F(ReplayAbrTest, DisabledFlagReturnsTheFrameLengthWhenNoRungLiesInTheRange) {
  ASSERT_EQ(ldac_replay_ABR_set_frmlen_range(abr_.handle, 10, 20), 0);
  EXPECT_EQ(Proc(CleanTick(8), /*flag_enable=*/0), 220);
  EXPECT_EQ(ldacBT_get_error_code(encoder_.handle), LDACBT_ERR_NONE);
}

TEST_F(ReplayAbrTest, CleanLinkRunsAtTheTopRung) {
  SendPathModel model(encoder_.handle, abr_.handle);
  for (int t = 0; t < 10 * kTicksPerSecond; ++t) {
    int frmlen = model.RunTick(10);
    ASSERT_EQ(frmlen, kTopFrmlen) << "tick " << t;
  }
  EXPECT_EQ(ldacBT_get_bitrate(encoder_.handle), 990);
  EXPECT_EQ(model.overflows(), 0u);
  EXPECT_EQ(model.holds(), 0u);
}

// A 40 ms gap without sent packets fills L2CAP once and leaves packets in the queue.
TEST_F(ReplayAbrTest, SingleGapKeepsTheTopRung) {
  SendPathModel model(encoder_.handle, abr_.handle);
  for (int t = 0; t < 10 * kTicksPerSecond; ++t) {
    double radio = t / 2 == 3 * kTicksPerSecond / 2 ? 0 : 10;
    ASSERT_EQ(model.RunTick(radio), kTopFrmlen) << "tick " << t;
  }
  EXPECT_GT(model.holds(), 0u);
  EXPECT_EQ(model.overflows(), 0u);
}

TEST_F(ReplayAbrTest, IsolatedGapsInCleanRfKeepTheTopRung) {
  SendPathModel model(encoder_.handle, abr_.handle);
  for (int t = 0; t < 30 * kTicksPerSecond; ++t) {
    double radio = t % 15 == 7 ? 0 : 10;
    ASSERT_EQ(model.RunTick(radio), kTopFrmlen) << "tick " << t;
  }
  EXPECT_EQ(model.overflows(), 0u);
}

TEST_F(ReplayAbrTest, FadeStepsDownWithoutDropsAndRecoversToTheTopRung) {
  SendPathModel model(encoder_.handle, abr_.handle);
  const int fade_start = 5 * kTicksPerSecond;
  const int fade_end = fade_start + 3 * kTicksPerSecond;
  int lowest_in_fade = kTopFrmlen;
  int recovered_at = -1;
  for (int t = 0; t < 15 * kTicksPerSecond; ++t) {
    bool fading = t >= fade_start && t < fade_end;
    int frmlen = model.RunTick(fading ? 1.5 : 10);
    ASSERT_EQ(kRungs2Dh5.count(frmlen), 1u) << "tick " << t << " frmlen " << frmlen;
    if (fading) {
      lowest_in_fade = std::min(lowest_in_fade, frmlen);
    } else if (t >= fade_end && frmlen == kTopFrmlen && recovered_at < 0) {
      recovered_at = t;
    }
  }
  // The encoder makes 7.5 frames per tick, so 1.5 packets per tick need at least 5 frames per
  // packet, a frame length of 132 or less.
  EXPECT_LE(lowest_in_fade, 132);
  EXPECT_EQ(model.overflows(), 0u);
  ASSERT_GE(recovered_at, fade_end);
  EXPECT_LE(recovered_at - fade_end, 3 * kTicksPerSecond);
  EXPECT_EQ(ldacBT_get_frmlen(encoder_.handle), kTopFrmlen);
}

// Busy RF: the radio sends 5 packets per tick, and 1.5 during frequent bad stretches. At the 3.75
// packets per tick of the top rung, the data path often holds packets back, but the queue is
// mostly short.
TwoStateRadio BusyRfRadio() { return TwoStateRadio(5, 1.5, 0.25, 0.45); }

TEST_F(ReplayAbrTest, FrequentLinkHoldsStepDownBeforeTheFirstOverflowAndRiseAWindowLater) {
  constexpr int kTicks = 30 * kTicksPerSecond;
  int first_overflow = -1;
  {
    EncoderHandle encoder;
    ReplayAbrHandle abr;
    InitEncoder(encoder.handle, kMtu2Dh5);
    ASSERT_EQ(ldacBT_set_frmlen(encoder.handle, kTopFrmlen), 0);
    ASSERT_EQ(ldac_replay_ABR_init(abr.handle, kWindowTicks, kLinkHoldPackets, kMinFrmlen,
                                   kTopFrmlen),
              0);
    SendPathModel pinned(encoder.handle, abr.handle);
    TwoStateRadio radio = BusyRfRadio();
    for (int t = 0; t < kTicks && first_overflow < 0; ++t) {
      pinned.RunTick(radio(), /*flag_enable=*/0);
      if (pinned.overflows() > 0) {
        first_overflow = t;
      }
    }
    ASSERT_GE(first_overflow, 0)
            << "the queue must overflow at the top rung with the busy RF radio";
  }
  SendPathModel model(encoder_.handle, abr_.handle);
  TwoStateRadio radio = BusyRfRadio();
  int first_step_down = -1;
  int last_step_down = -1;
  int previous = model.RunTick(radio());
  ASSERT_EQ(previous, kTopFrmlen);
  for (int t = 1; t < kTicks; ++t) {
    int frmlen = model.RunTick(radio());
    if (frmlen < previous) {
      last_step_down = t;
      if (first_step_down < 0) {
        first_step_down = t;
      }
    }
    if (frmlen > previous) {
      EXPECT_GE(t - last_step_down, static_cast<int>(kWindowTicks)) << "rise at tick " << t;
    }
    previous = frmlen;
  }
  EXPECT_EQ(model.overflows(), 0u);
  ASSERT_GE(first_step_down, 0);
  EXPECT_LT(first_step_down, first_overflow);
}

TEST_F(ReplayAbrTest, OverflowStepsDownAtOnceAndBlocksTheReturnWhileRemembered) {
  ASSERT_EQ(Proc(CleanTick(8)), kTopFrmlen);
  LDAC_REPLAY_ABR_TICK overflow = CleanTick(8);
  overflow.queue_overflows = 1;
  overflow.sent_packets = 0;
  // An overflow at 2 frames per packet blocks only the rungs of 2 frames per packet.
  EXPECT_EQ(Proc(overflow), 220);
  // The overflow leaves the memory together with the tick before it, after window_ticks clean
  // ticks. The ticks recorded while it was remembered needed more room than the top rung has, and
  // they leave the memory after another window_ticks clean ticks.
  for (unsigned int t = 1; t < 2 * kWindowTicks - 1; ++t) {
    ASSERT_LT(Proc(CleanTick(8)), kTopFrmlen) << "clean tick " << t;
  }
  EXPECT_EQ(Proc(CleanTick(8)), kTopFrmlen);
}

TEST_F(ReplayAbrTest, DataPathDropStepsDownLikeAnOverflow) {
  ASSERT_EQ(Proc(CleanTick(8)), kTopFrmlen);
  LDAC_REPLAY_ABR_TICK drop = CleanTick(8);
  drop.data_path_drops = 1;
  EXPECT_EQ(Proc(drop), 220);
}

// A tick whose data path dropped more packets than it took tells that the link sent none of them.
// The clean ticks after it show a link of 2 packets per tick, 8 frames at 4 frames per packet, which
// cannot carry the 2.67 packets per tick of 3 frames per packet.
TEST_F(ReplayAbrTest, MoreDataPathDropsThanSentPacketsCountNoLinkPackets) {
  ASSERT_EQ(ldacBT_set_frmlen(encoder_.handle, kTopFrmlen), 0);
  LDAC_REPLAY_ABR_TICK drop = CleanTick(8);
  drop.sent_packets = 1;
  drop.data_path_drops = 3;
  ASSERT_EQ(Proc(drop, /*flag_enable=*/0), kTopFrmlen);
  ASSERT_EQ(ldacBT_set_frmlen(encoder_.handle, 165), 0);
  LDAC_REPLAY_ABR_TICK clean = CleanTick(8);
  clean.sent_packets = 2;
  for (unsigned int t = 1; t < kWindowTicks; ++t) {
    ASSERT_EQ(Proc(clean, /*flag_enable=*/0), 165) << "tick " << t;
  }
  EXPECT_EQ(Proc(clean), 165);
}

TEST_F(ReplayAbrTest, ResetForgetsTheTicksAndKeepsTheRange) {
  ASSERT_EQ(ldac_replay_ABR_set_frmlen_range(abr_.handle, kMinFrmlen, 220), 0);
  ASSERT_EQ(Proc(CleanTick(8)), 220);
  LDAC_REPLAY_ABR_TICK overflow = CleanTick(8);
  overflow.queue_overflows = 1;
  ASSERT_EQ(Proc(overflow), 165);
  ASSERT_EQ(Proc(CleanTick(8)), 165);
  ASSERT_EQ(ldac_replay_ABR_reset(abr_.handle), 0);
  EXPECT_EQ(Proc(CleanTick(8)), 220);
  EXPECT_EQ(Proc(CleanTick(8)), 220);
}

TEST_F(ReplayAbrTest, LoweredHighestFrmlenStepsDownAtOnceAndKeepsTheMemory) {
  ASSERT_EQ(Proc(CleanTick(8)), kTopFrmlen);
  LDAC_REPLAY_ABR_TICK overflow = CleanTick(8);
  overflow.queue_overflows = 1;
  ASSERT_EQ(Proc(overflow), 220);
  ASSERT_EQ(ldac_replay_ABR_set_frmlen_range(abr_.handle, kMinFrmlen, 165), 0);
  EXPECT_EQ(Proc(CleanTick(8)), 165);
  ASSERT_EQ(ldac_replay_ABR_set_frmlen_range(abr_.handle, kMinFrmlen, kTopFrmlen), 0);
  EXPECT_EQ(Proc(CleanTick(8)), 220);
  // The remembered overflow at 2 frames per packet still blocks the top rung.
  EXPECT_EQ(Proc(CleanTick(8)), 220);
}

TEST_F(ReplayAbrTest, FollowsTheQueueLimit) {
  ASSERT_EQ(Proc(CleanTick(8)), kTopFrmlen);
  // 8 frames make 4 packets of 2 frames in a tick, so the last packet arrives behind 3 packets
  // with its 2 encode calls: 2 frames per packet need a limit of 5.
  LDAC_REPLAY_ABR_TICK tick = CleanTick(8);
  tick.queue_limit_packets = 5;
  EXPECT_EQ(Proc(tick), kTopFrmlen);
  // At a limit of 4, every rung lacks room for the packets of the tick ahead of its last one: 2, 3
  // and 4 frames per packet lack one packet each, so the encoder runs at the lowest of them.
  tick.queue_limit_packets = 4;
  EXPECT_EQ(Proc(tick), 165);
  // Back at the full limit, the encoder climbs one rung per tick.
  tick.queue_limit_packets = kQueueLimit;
  EXPECT_EQ(Proc(tick), 220);
  EXPECT_EQ(Proc(tick), kTopFrmlen);
}

// At 96 kHz a frame takes 2 encode calls, so 2 frames per packet need a limit of 7.
TEST_F(ReplayAbrTest, FollowsTheQueueLimitInEncodeCallsOfThePacket) {
  InitEncoder(encoder_.handle, kMtu2Dh5, 96000);
  ASSERT_EQ(Proc(CleanTick(8)), kTopFrmlen);
  LDAC_REPLAY_ABR_TICK tick = CleanTick(8);
  tick.queue_limit_packets = 7;
  EXPECT_EQ(Proc(tick), kTopFrmlen);
  // At a limit of 6, 2 frames per packet lack one packet of room and every other rung lacks more.
  tick.queue_limit_packets = 6;
  EXPECT_EQ(Proc(tick), kTopFrmlen);
  EXPECT_EQ(Proc(CleanTick(8)), kTopFrmlen);
}

TEST_F(ReplayAbrTest, SmallestQueueLimitOfTheTopRungRunsWithoutOverflow) {
  for (auto [sample_rate, limit] : {std::pair{48000, 5u}, std::pair{96000, 7u}}) {
    EncoderHandle encoder;
    ReplayAbrHandle abr;
    InitEncoder(encoder.handle, kMtu2Dh5, sample_rate);
    ASSERT_EQ(ldac_replay_ABR_init(abr.handle, kWindowTicks, kLinkHoldPackets, kMinFrmlen,
                                   kTopFrmlen),
              0);
    SendPathModel model(encoder.handle, abr.handle, sample_rate);
    model.set_queue_limit(limit);
    for (int t = 0; t < 10 * kTicksPerSecond; ++t) {
      ASSERT_EQ(model.RunTick(10), kTopFrmlen) << sample_rate << " Hz tick " << t;
    }
    EXPECT_EQ(model.overflows(), 0u) << sample_rate << " Hz";
  }
}

TEST_F(ReplayAbrTest, FadeAt96KhzStepsDownWithoutDrops) {
  InitEncoder(encoder_.handle, kMtu2Dh5, 96000);
  SendPathModel model(encoder_.handle, abr_.handle, 96000);
  const int fade_start = 5 * kTicksPerSecond;
  const int fade_end = fade_start + 3 * kTicksPerSecond;
  int lowest_in_fade = kTopFrmlen;
  for (int t = 0; t < 12 * kTicksPerSecond; ++t) {
    bool fading = t >= fade_start && t < fade_end;
    int frmlen = model.RunTick(fading ? 1.5 : 10);
    ASSERT_EQ(kRungs2Dh5.count(frmlen), 1u) << "tick " << t << " frmlen " << frmlen;
    if (fading) {
      lowest_in_fade = std::min(lowest_in_fade, frmlen);
    }
  }
  EXPECT_LE(lowest_in_fade, 132);
  EXPECT_EQ(model.overflows(), 0u);
  EXPECT_EQ(ldacBT_get_frmlen(encoder_.handle), kTopFrmlen);
}

TEST_F(ReplayAbrTest, SamplingFrequencyChangeForgetsTheMemory) {
  ASSERT_EQ(Proc(CleanTick(8)), kTopFrmlen);
  LDAC_REPLAY_ABR_TICK overflow = CleanTick(8);
  overflow.queue_overflows = 1;
  ASSERT_LT(Proc(overflow), kTopFrmlen);
  InitEncoder(encoder_.handle, kMtu2Dh5, 96000);
  EXPECT_EQ(Proc(CleanTick(8)), kTopFrmlen);
}

// With a queue limit of 10 at 96 kHz, the lowest rungs overflow from an empty queue, since a packet
// of 6 frames takes 12 encode calls. The controller must not overflow more than the best rung held
// fixed on the same radio.
TEST_F(ReplayAbrTest, SmallQueueLimitOverflowsNoMoreThanTheBestFixedRung) {
  constexpr int kSampleRate96k = 96000;
  constexpr unsigned int kSmallLimit = 10;
  auto run = [&](std::optional<int> fixed_frmlen) {
    EncoderHandle encoder;
    ReplayAbrHandle abr;
    InitEncoder(encoder.handle, kMtu2Dh5, kSampleRate96k);
    EXPECT_EQ(ldac_replay_ABR_init(abr.handle, kWindowTicks, kLinkHoldPackets, kMinFrmlen,
                                   kTopFrmlen),
              0);
    if (fixed_frmlen) {
      EXPECT_EQ(ldacBT_set_frmlen(encoder.handle, *fixed_frmlen), 0);
    }
    SendPathModel model(encoder.handle, abr.handle, kSampleRate96k);
    model.set_queue_limit(kSmallLimit);
    for (int t = 0; t < 30 * kTicksPerSecond; ++t) {
      model.RunTick(2, /*flag_enable=*/fixed_frmlen ? 0 : 1);
    }
    return model.overflows();
  };
  unsigned int best_fixed = std::numeric_limits<unsigned int>::max();
  for (int frmlen : kRungs2Dh5) {
    best_fixed = std::min(best_fixed, run(frmlen));
  }
  EXPECT_LE(run(std::nullopt), best_fixed);
}

// At 48 kHz and a limit of 6, 2 and 3 frames per packet overflow at a radio of 2 packets per tick.
// The first held tick at the top rung leaves 2 packets of 2 frames in the queue, one packet of 4
// frames, so 4 frames per packet fit next to the 4 encode calls of a packet. From there the encoder
// climbs one rung per tick, and the link holds at 3 frames per packet bring it down before the
// queue overflows.
TEST_F(ReplayAbrTest, ClimbAtASmallQueueLimitTriesEachRung) {
  constexpr unsigned int kSmallLimit = 6;
  SendPathModel model(encoder_.handle, abr_.handle);
  model.set_queue_limit(kSmallLimit);
  std::set<int> frmlens;
  for (int t = 0; t < 30 * kTicksPerSecond; ++t) {
    frmlens.insert(model.RunTick(2));
  }
  EXPECT_EQ(model.overflows(), 0u);
  EXPECT_TRUE(frmlens.contains(220));
}

// Queued packets of 3 frames make packets of 2 frames: 16 queued packets carry 48 frames, 24 packets
// of 2 frames. With the 3 packets of 2 frames of the tick ahead of its last one, 2 frames per packet
// need 27 packets of room, and the queue limit of 28 leaves 26 next to the 2 calls of a packet.
TEST_F(ReplayAbrTest, QueuedPacketsCountInPacketsOfTheRung) {
  LDAC_REPLAY_ABR_TICK queued = {.queue_packets = 16,
                                 .sent_packets = 4,
                                 .link_holds = 0,
                                 .queue_overflows = 0,
                                 .data_path_drops = 0,
                                 .frames = 8,
                                 .queue_limit_packets = kQueueLimit};
  EXPECT_EQ(Proc(queued), 220);
  ASSERT_EQ(ldac_replay_ABR_reset(abr_.handle), 0);
  // 15 queued packets carry 45 frames, 23 packets of 2 frames, so 2 frames per packet need 26.
  queued.queue_packets = 15;
  EXPECT_EQ(Proc(queued), kTopFrmlen);
}

// At MTU 1021 the encoder starts with the 661 bytes of 2-DH5 links for frames, 3 frames of 220
// bytes. 1003 bytes hold 4 of them, so the first tick sets the frame length again.
TEST_F(ReplayAbrTest, LargerMtuMovesTheTopRungToMoreFramesPerPacket) {
  InitEncoder(encoder_.handle, kMtu3Dh5);
  ASSERT_EQ(ldac_replay_ABR_set_frmlen_range(abr_.handle, kMinFrmlen, 220), 0);
  ASSERT_EQ(ldacBT_get_frmlen(encoder_.handle), 220);
  ASSERT_EQ(ldacBT_get_nfrm_in_tx_pkt(encoder_.handle), 3);
  EXPECT_EQ(Proc(CleanTick(8)), 220);
  EXPECT_EQ(ldacBT_get_nfrm_in_tx_pkt(encoder_.handle), 4);
  LDAC_REPLAY_ABR_TICK drop = CleanTick(8);
  drop.data_path_drops = 1;
  // 1003 bytes hold 5 frames of 200 bytes, header included.
  EXPECT_EQ(Proc(drop), 200);
  EXPECT_EQ(ldacBT_get_nfrm_in_tx_pkt(encoder_.handle), 5);
}

// The longest mono frame, 256 bytes and its 3 header bytes, fits twice into 661 bytes. The mono
// encoder starts at 110 bytes, 6 frames per packet, and climbs one rung per tick through 132, 165
// and 220 bytes to it, which the overflow at 2 frames per packet in stereo would block.
TEST_F(ReplayAbrTest, ChannelModeChangeForgetsTheMemoryAndRebuildsTheRungs) {
  const int top_mono = ldacBT_get_max_frmlen_of_cm(LDACBT_CHANNEL_MODE_MONO);
  ASSERT_EQ(Proc(CleanTick(8)), kTopFrmlen);
  LDAC_REPLAY_ABR_TICK overflow = CleanTick(8);
  overflow.queue_overflows = 1;
  ASSERT_EQ(Proc(overflow), 220);
  InitEncoder(encoder_.handle, kMtu2Dh5, kSampleRate, LDACBT_CHANNEL_MODE_MONO);
  for (int expected : {132, 165, 220, top_mono}) {
    EXPECT_EQ(Proc(CleanTick(8)), expected);
  }
  EXPECT_EQ(ldacBT_get_nfrm_in_tx_pkt(encoder_.handle), 2);
  ASSERT_LT(Proc(overflow), top_mono);
  InitEncoder(encoder_.handle, kMtu2Dh5);
  EXPECT_EQ(Proc(CleanTick(8)), kTopFrmlen);
}

TEST_F(ReplayAbrTest, MtuChangeForgetsTheMemory) {
  ASSERT_EQ(ldac_replay_ABR_set_frmlen_range(abr_.handle, kMinFrmlen, 515), 0);
  ASSERT_EQ(Proc(CleanTick(8)), kTopFrmlen);
  LDAC_REPLAY_ABR_TICK overflow = CleanTick(8);
  overflow.queue_overflows = 1;
  ASSERT_LT(Proc(overflow), kTopFrmlen);
  ASSERT_LT(Proc(CleanTick(8)), kTopFrmlen);
  InitEncoder(encoder_.handle, kMtu3Dh5);
  // 1021 - 18 header bytes leave 1003 bytes, 501 for each of 2 frames.
  EXPECT_EQ(Proc(CleanTick(8)), 501);
}

TEST_F(ReplayAbrTest, RaisedHighestFrmlenAddsTheTopRung) {
  ASSERT_EQ(ldac_replay_ABR_set_frmlen_range(abr_.handle, kMinFrmlen, 220), 0);
  for (int t = 0; t < 3; ++t) {
    ASSERT_EQ(Proc(CleanTick(8)), 220);
  }
  ASSERT_EQ(ldac_replay_ABR_set_frmlen_range(abr_.handle, kMinFrmlen, kTopFrmlen), 0);
  EXPECT_EQ(Proc(CleanTick(8)), kTopFrmlen);
}

// The link sends the 2.5 packets per tick of 3 frames per packet and leaves one packet in the queue
// at every tick.
LDAC_REPLAY_ABR_TICK SteadyQueueTick(int t, unsigned int link_holds) {
  return {.queue_packets = 1,
          .sent_packets = t % 2 == 0 ? 2u : 3u,
          .link_holds = link_holds,
          .queue_overflows = 0,
          .data_path_drops = 0,
          .frames = t % 2 == 0 ? 7u : 8u,
          .queue_limit_packets = kQueueLimit};
}

TEST_F(ReplayAbrTest, SteadyQueueWithoutHoldsKeepsTheRungAndWaitsForALinkThatCarriesMore) {
  ASSERT_EQ(ldac_replay_ABR_set_frmlen_range(abr_.handle, kMinFrmlen, 220), 0);
  for (int t = 0; t < 2 * static_cast<int>(kWindowTicks); ++t) {
    ASSERT_EQ(Proc(SteadyQueueTick(t, /*link_holds=*/0)), 220) << "tick " << t;
  }
  ASSERT_EQ(ldac_replay_ABR_set_frmlen_range(abr_.handle, kMinFrmlen, kTopFrmlen), 0);
  EXPECT_EQ(Proc(SteadyQueueTick(0, /*link_holds=*/0)), 220);
}

// A hold at every tick means the link had all the packets it takes at every tick, so its load at 3
// frames per packet reaches 1 within a window.
TEST_F(ReplayAbrTest, SteadyQueueWithHoldsStepsDownWithinAWindow) {
  ASSERT_EQ(ldac_replay_ABR_set_frmlen_range(abr_.handle, kMinFrmlen, 220), 0);
  int first_step_down = -1;
  for (int t = 0; t < static_cast<int>(kWindowTicks) && first_step_down < 0; ++t) {
    if (Proc(SteadyQueueTick(t, /*link_holds=*/1)) < 220) {
      first_step_down = t;
    }
  }
  EXPECT_GE(first_step_down, 0);
}

TEST_F(ReplayAbrTest, DisabledFlagRemembersTicksWithoutChangingTheFrameLength) {
  int initial = ldacBT_get_frmlen(encoder_.handle);
  ASSERT_EQ(initial, 220);
  LDAC_REPLAY_ABR_TICK overflow = CleanTick(8);
  overflow.queue_overflows = 1;
  EXPECT_EQ(Proc(overflow, /*flag_enable=*/0), initial);
  EXPECT_EQ(Proc(CleanTick(8), /*flag_enable=*/0), initial);
  EXPECT_EQ(ldacBT_get_frmlen(encoder_.handle), initial);
  // The overflow at 3 frames per packet, remembered while disabled, moves the encoder to 165, the
  // longest frame length with more than 3 frames per packet.
  EXPECT_EQ(Proc(CleanTick(8)), 165);
}

}  // namespace
