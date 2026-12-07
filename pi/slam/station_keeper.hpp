// pi/slam/station_keeper.hpp: what roverslam does at a station, on the map thread (rs-map): picks the keyframes, finds their
// corner features, writes them and the map to disk, and queues the announcements for the bus thread. Never on rs-core
// and never per frame: a station is a stop of several seconds, and the work (a few full-size decodes, ORB on each,
// a few fsyncs) takes well under one second on the Pi's core; while it runs the mapper's events wait in
// their ring (2048 deep, 55 s) and the camera's frames in the frame ring (they are dropped when it is full: nothing waits).
//
//   rs-frame   copies each frame's JPEG into the frame ring (slam_app.hpp) with its time and sharpness
//   rs-map     drain_frames() moves them to a history of the last kHistory frames; the MapWorker's detector says a station is
//              complete; on_station() chooses, describes, saves, announces
//   rs-bus     StationPublisher takes the announcements (station_publisher.hpp)
//
// SAVING (map_dir.hpp has the order): at each station, after its objects are on disk, a new revision of the map is committed:
// the tiles as the mapper has them, the station list, the keyframes. At a clean shutdown a last one is committed (flagged
// clean) when the map has changed since the last. A power cut loses the work since the last station.
#ifndef ROVER_SLAM_STATION_KEEPER_HPP
#define ROVER_SLAM_STATION_KEEPER_HPP

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "attitude.hpp"
#include "boot_clock.hpp"
#include "frame_origin.hpp"
#include "frame_source.hpp"
#include "keyframe.hpp"
#include "map_dir.hpp"
#include "map_service.hpp"
#include "spsc_ring.hpp"
#include "station_publisher.hpp"

namespace rover {
namespace slam {

constexpr std::size_t kHistory = 224;  // frames kept: 15 s at the camera's 15 a second
constexpr std::size_t kMaxFullGrey = static_cast<std::size_t>(1280) * 960;

struct KeeperConfig {
  std::string root;                  // the maps' directory; empty: nothing is saved and no keyframe is kept
  std::string map_id;
  std::int64_t pan_lag_ns = 0;
  KeyframeRule rule;
  float cell_m = 0.05f;
  std::string boot_id;
};

struct KeeperStats {
  std::uint64_t stations = 0, keyframes = 0, keyframes_no_frame = 0, decode_failures = 0, describe_failures = 0;
  std::uint64_t saves = 0, save_failures = 0, frames_seen = 0, frames_too_big = 0;
  std::int64_t decode_ns_sum = 0, decode_ns_max = 0;
  std::int64_t describe_ns_sum = 0, describe_ns_max = 0;   // ORB on one full-size frame
  std::int64_t station_ns_sum = 0, station_ns_max = 0;     // a station's whole work
  std::int64_t save_ns_sum = 0, save_ns_max = 0;           // a revision's commit
  std::uint64_t features_sum = 0, jpeg_bytes_sum = 0, save_bytes_last = 0;
  std::int64_t last_save_ns = 0;
};

class Keeper : public StationHandler {
 public:
  Keeper(const KeeperConfig& cfg, GreyDecoder* decoder, KeyframeDescriber* describer, SpscRing<KeyFrameSlot>* frames, SpscRing<KeepMsg>* out)
      : cfg_(cfg), decoder_(decoder), describer_(describer), frames_(frames), out_(out), hist_(new KeyFrameSlot[kHistory]), grey_(kMaxFullGrey), md_(cfg.root, cfg.map_id) {}

  // The map this run goes on with (null: a new map). Opens the directory when saving.
  bool start(const LoadedMap* loaded, std::string* err) {
    if (loaded != nullptr) {
      info_ = loaded->info;
      for (const StationRow& s : info_.stations) next_station_ = std::max<std::uint32_t>(next_station_, s.id + 1);
      for (const KeyframeRow& k : info_.keyframes) next_kf_ = std::max<std::uint32_t>(next_kf_, k.id + 1);
      saved_revision_ = info_.map_revision;
    }
    info_.map_id = cfg_.map_id;
    info_.cell_m = cfg_.cell_m;
    info_.boot_id = cfg_.boot_id;
    if (cfg_.root.empty()) return true;
    if (!md_.open(&next_seq_)) {
      *err = md_.error();
      return false;
    }
    open_ = true;
    return true;
  }

  // The IMU thread's accelerometer samples for the keyframes' attitude (not owned; null: no attitude is kept).
  void set_imu_ring(SpscRing<ImuMsg>* ring) { imu_ = ring; }

  // The accelerometer samples into the attitude track (rs-map, every pass and before a station is made).
  void drain_imu() {
    if (imu_ == nullptr) return;
    while (ImuMsg* m = imu_->front()) {
      if (m->kind == 0 && m->report_id == 0x01) att_.add_accel(m->t_ns, static_cast<double>(m->v[0]), static_cast<double>(m->v[1]), static_cast<double>(m->v[2]));
      imu_->pop();
    }
  }

  std::uint32_t next_station_id() const { return next_station_; }
  bool saving() const { return open_; }
  const KeeperStats& stats() const { return stats_; }
  const std::string& keyframe_dir_root() const { return md_.path(); }
  const std::vector<StationRow>& station_rows() const { return info_.stations; }

  // The frame ring's frames into the history (rs-map, every pass).
  void drain_frames() {
    while (KeyFrameSlot* s = frames_->front()) {
      ++stats_.frames_seen;
      std::size_t pos;
      if (count_ < kHistory) {
        pos = (head_ + count_) % kHistory;
        ++count_;
      } else {  // full: the oldest is overwritten
        pos = head_;
        head_ = (head_ + 1) % kHistory;
      }
      copy_slot(&hist_[pos], *s);
      frames_->pop();
    }
  }

  // StationHandler: a station is complete (rs-map).
  void on_station(const Station& st_in, const Mapper& mapper, const PoseIn& last_pose, bool have_last) override {
    const std::int64_t t0 = boot_ns();
    drain_frames();
    drain_imu();
    Station st = st_in;
    st.n_keyframes = 0;
    ++stats_.stations;
    const std::int64_t wall = wall_ns(), boot = boot_ns();
    StationRow row;
    row.id = st.id;
    row.x = st.x;
    row.y = st.y;
    row.heading = st.heading;
    for (int k = 0; k < 9; ++k) row.cov[k] = st.cov[k];
    row.t_stop_boot_ns = st.t_stop_ns;
    row.stamp_wall_ns = wall - (boot - st.t_stop_ns);
    std::vector<KeyframeRow> kfs;
    if (open_ && decoder_ != nullptr && describer_ != nullptr) {
      FrameInfo infos[kHistory];
      std::size_t idx[kHistory];
      std::size_t n = 0;
      for (std::size_t i = 0; i < count_; ++i) {
        const KeyFrameSlot& f = hist_[(head_ + i) % kHistory];
        if (f.sensor_boot_ns < st.t_stop_ns - 1000000000LL || f.sensor_boot_ns > st.t_end_ns + 1000000000LL) continue;
        infos[n].t_ns = f.sensor_boot_ns;
        infos[n].sharpness = f.sharpness;
        idx[n++] = i;
      }
      KeyframePick picks[kMaxStationKeyframes];
      const std::size_t np = choose_keyframes(st, infos, n, cfg_.rule, picks);
      if (np == 0) ++stats_.keyframes_no_frame;
      for (std::size_t p = 0; p < np; ++p) {
        const KeyFrameSlot& f = hist_[(head_ + idx[picks[p].frame]) % kHistory];
        int w = 0, h = 0;
        const std::int64_t d0 = boot_ns();
        if (!decoder_->decode_full_grey(f.data, f.size, grey_.data(), grey_.size(), &w, &h)) {
          ++stats_.decode_failures;
          continue;
        }
        const std::int64_t d1 = boot_ns();
        FeatureSet fs;
        if (!describer_->describe(grey_.data(), w, h, &fs)) {
          ++stats_.describe_failures;
          continue;
        }
        const std::int64_t d2 = boot_ns();
        stats_.decode_ns_sum += d1 - d0;
        stats_.decode_ns_max = std::max(stats_.decode_ns_max, d1 - d0);
        stats_.describe_ns_sum += d2 - d1;
        stats_.describe_ns_max = std::max(stats_.describe_ns_max, d2 - d1);
        KeyframeRow k;
        k.id = next_kf_++;
        k.station_id = st.id;
        k.pan_deg = picks[p].pan_deg;
        k.x = st.x;
        k.y = st.y;
        k.heading = st.heading;
        k.capture_wall_ns = wall - (boot - f.sensor_boot_ns);
        if (imu_ != nullptr) {
          const Attitude at = att_.at(f.sensor_boot_ns);
          k.att_valid = at.valid;
          k.att_pitch_rad = at.pitch_down_rad;
          k.att_roll_rad = at.roll_right_rad;
        }
        if (!md_.write_keyframe(&k, f.sensor_boot_ns, f.data, f.size, fs)) {
          ++stats_.save_failures;
          last_error_ = md_.error();
          continue;
        }
        stats_.features_sum += fs.points.size();
        stats_.jpeg_bytes_sum += f.size;
        ++stats_.keyframes;
        st.keyframe_ids[st.n_keyframes++] = k.id;
        row.keyframe_ids.push_back(k.id);
        kfs.push_back(k);
      }
    }
    bool durable = true;
    if (open_) {
      durable = md_.write_station(st, row.stamp_wall_ns);
      if (!durable) {
        ++stats_.save_failures;
        last_error_ = md_.error();
      }
    }
    if (durable) {
      info_.stations.push_back(row);
      for (const KeyframeRow& k : kfs) info_.keyframes.push_back(k);
      next_station_ = std::max(next_station_, st.id + 1);
      if (open_) commit(mapper, last_pose, have_last, false);
      queue_announcements(st, row, kfs, mapper.grid().revision());
    }
    const std::int64_t dt = boot_ns() - t0;
    stats_.station_ns_sum += dt;
    stats_.station_ns_max = std::max(stats_.station_ns_max, dt);
  }

  // StationHandler: the run is ending cleanly (rs-map, after the last event).
  void on_finish(const Mapper& mapper, const PoseIn& last_pose, bool have_last) override {
    if (!open_) return;
    drain_frames();
    if (saved_once_ && mapper.grid().revision() == saved_revision_ && info_.clean) return;
    if (!saved_once_ && mapper.grid().tiles() == 0 && info_.stations.empty()) return;  // nothing to keep
    commit(mapper, last_pose, have_last, true);
  }

  const std::string& last_error() const { return last_error_; }

 private:
  static void copy_slot(KeyFrameSlot* d, const KeyFrameSlot& s) {
    d->sensor_boot_ns = s.sensor_boot_ns;
    d->arrival_ns = s.arrival_ns;
    d->index = s.index;
    d->sharpness = s.sharpness;
    d->size = s.size;
    std::memcpy(d->data, s.data, s.size);
  }

  void queue_announcements(const Station& st, const StationRow& row, const std::vector<KeyframeRow>& kfs, std::uint64_t revision) {
    for (const KeyframeRow& k : kfs) {
      KeepMsg* m = out_->claim();
      if (m == nullptr) continue;
      m->kind = KeepMsg::kKeyframe;
      m->map_revision = revision;
      m->kf_id = k.id;
      m->kf_station = k.station_id;
      m->x = static_cast<float>(k.x);
      m->y = static_cast<float>(k.y);
      m->yaw = static_cast<float>(k.heading);
      m->pan_rad = static_cast<float>(k.pan_deg * 3.14159265358979323846 / 180.0);
      m->capture_wall_ns = static_cast<std::uint64_t>(k.capture_wall_ns);
      out_->publish();
    }
    KeepMsg* m = out_->claim();
    if (m == nullptr) return;
    m->kind = KeepMsg::kStation;
    m->map_revision = revision;
    m->station = StationMsg();
    m->station.id = st.id;
    m->station.x = static_cast<float>(st.x);
    m->station.y = static_cast<float>(st.y);
    m->station.yaw = static_cast<float>(st.heading);
    m->station.stamp_ns = static_cast<std::uint64_t>(row.stamp_wall_ns);
    m->station.n_keyframes = st.n_keyframes;
    for (std::uint32_t k = 0; k < st.n_keyframes; ++k) m->station.keyframe_ids[k] = st.keyframe_ids[k];
    m->station.var_x = static_cast<float>(st.cov[0]);
    m->station.var_y = static_cast<float>(st.cov[4]);
    out_->publish();
  }

  void commit(const Mapper& mapper, const PoseIn& last_pose, bool have_last, bool clean) {
    const std::int64_t t0 = boot_ns();
    std::vector<MapStore::TileRef> refs;
    refs.reserve(mapper.grid().tiles());
    mapper.grid().for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
      refs.push_back(MapStore::TileRef{tx, ty, mapper.grid().tile_revision(tx, ty), cells});
    });
    info_.seq = next_seq_;
    info_.map_revision = mapper.grid().revision();
    info_.saved_wall_ns = wall_ns();
    info_.clean = clean;
    info_.have_last_pose = have_last;
    if (have_last) {
      info_.last_x = last_pose.x;
      info_.last_y = last_pose.y;
      info_.last_heading = last_pose.heading;
    }
    if (md_.commit(&info_, refs.data(), refs.size())) {
      ++next_seq_;
      ++stats_.saves;
      saved_once_ = true;
      saved_revision_ = info_.map_revision;
      stats_.save_bytes_last = revision_bytes();
    } else {
      ++stats_.save_failures;
      last_error_ = md_.error();
      info_.clean = false;
    }
    const std::int64_t dt = boot_ns() - t0;
    stats_.last_save_ns = dt;
    stats_.save_ns_sum += dt;
    stats_.save_ns_max = std::max(stats_.save_ns_max, dt);
  }

  // The size of the revision just written (its tiles file and manifest).
  std::uint64_t revision_bytes() const {
    std::uint64_t n = 0;
    const std::string dir = md_.path() + "/" + map_dir_detail::rev_name(next_seq_ - 1);
    for (const char* f : {"/tiles.rvmap", "/manifest"}) {
      struct stat st;
      if (::stat((dir + f).c_str(), &st) == 0) n += static_cast<std::uint64_t>(st.st_size);
    }
    return n;
  }

  KeeperConfig cfg_;
  GreyDecoder* decoder_;
  KeyframeDescriber* describer_;
  SpscRing<KeyFrameSlot>* frames_;
  SpscRing<KeepMsg>* out_;
  SpscRing<ImuMsg>* imu_ = nullptr;
  AttitudeTrack att_;
  std::unique_ptr<KeyFrameSlot[]> hist_;
  std::size_t head_ = 0, count_ = 0;
  std::vector<unsigned char> grey_;
  MapDir md_;
  RevisionInfo info_;
  bool open_ = false, saved_once_ = false;
  std::uint64_t next_seq_ = 1, saved_revision_ = 0;
  std::uint32_t next_station_ = 0, next_kf_ = 0;
  std::string last_error_;
  KeeperStats stats_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_STATION_KEEPER_HPP
