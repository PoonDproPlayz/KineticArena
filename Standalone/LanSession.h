#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <deque>
#include <string>
#include <thread>
#include <vector>

namespace rtc {
class DataChannel;
class PeerConnection;
class WebSocket;
}

class LanSession {
 public:
  enum class Role { None, Host, Client };
  enum class State { Idle, Starting, Waiting, PackageReady, Ready, Connected, Failed, Stopped };

  struct Input {
    float throttle = 0.0f;
    float turn = 0.0f;
    float weapon = 0.0f;
  };

  struct Snapshot {
    double time = 0.0;
    std::vector<double> qpos;
    std::vector<double> qvel;
  };

  LanSession();
  ~LanSession();
  LanSession(const LanSession&) = delete;
  LanSession& operator=(const LanSession&) = delete;

  bool StartHost(uint16_t port, std::vector<unsigned char> local_package,
                 const std::string& passphrase, std::string& error);
  bool StartClient(const std::string& address, uint16_t port,
                   std::vector<unsigned char> local_package,
                   const std::string& passphrase, std::string& error);
  bool StartWanHost(const std::string& signaling_url,
                    std::vector<unsigned char> local_package,
                    const std::string& passphrase, std::string& error);
  bool StartWanClient(const std::string& signaling_url,
                      const std::string& invite_code,
                      std::vector<unsigned char> local_package,
                      std::string& error);
  static bool GeneratePassphrase(std::string& passphrase);
  void Stop();

  State GetState() const;
  Role GetRole() const { return role_; }
  uint16_t BoundPort() const { return bound_port_.load(); }
  std::string InviteCode() const;
  bool IsWanTransport() const { return wan_transport_; }
  std::string Error() const;
  bool TakeRemotePackage(std::vector<unsigned char>& package);
  void MarkReady();
  bool SendInput(const Input& input);
  Input LatestRemoteInput() const;
  bool SendSnapshot(double time, const double* qpos, int nq,
                    const double* qvel, int nv);
  bool TakeLatestSnapshot(Snapshot& snapshot);

 private:
  struct Crypto;
  void Worker(std::string address, uint16_t port,
              std::vector<unsigned char> local_package,
              std::string passphrase, std::string signaling_url = {},
              std::string invite_code = {});
  void WanWorker(std::string signaling_url, std::string invite_code,
                 std::string passphrase);
  bool SendFrame(const std::vector<unsigned char>& plaintext);
  bool ReceiveFrame(std::vector<unsigned char>& plaintext);
  void SetState(State state, const std::string& error = {});
  void CloseSockets();
  void AttachDataChannel(const std::shared_ptr<rtc::DataChannel>& channel);
  bool SendSignal(const std::string& message);
  bool WaitForSignal(std::string& message, std::chrono::milliseconds timeout);
  bool WaitForRtcPacket(std::vector<unsigned char>& packet);
  void QueueSignal(std::string message);
  void QueueRtcPacket(std::vector<unsigned char> packet);

  mutable std::mutex state_mutex_;
  std::condition_variable ready_cv_;
  State state_ = State::Idle;
  std::string error_;
  std::string invite_code_;
  Role role_ = Role::None;
  std::atomic<bool> stopping_{false};
  std::atomic<uint16_t> bound_port_{0};
  bool ready_requested_ = false;
  std::vector<unsigned char> remote_package_;
  Input remote_input_;
  std::chrono::steady_clock::time_point remote_input_time_{};
  Snapshot snapshot_;
  bool snapshot_available_ = false;
  std::thread worker_;
  bool wan_transport_ = false;
  mutable std::mutex rtc_mutex_;
  std::shared_ptr<rtc::PeerConnection> peer_connection_;
  std::shared_ptr<rtc::DataChannel> data_channel_;
  std::shared_ptr<rtc::WebSocket> signaling_socket_;
  std::condition_variable rtc_cv_;
  bool signaling_open_ = false;
  bool data_channel_open_ = false;
  bool signaling_closed_ = false;
  std::deque<std::string> signaling_messages_;
  std::deque<std::vector<unsigned char>> rtc_packets_;
  size_t rtc_packet_bytes_ = 0;
  std::string signaling_error_;
  mutable std::mutex socket_mutex_;
  uintptr_t listen_socket_ = ~uintptr_t(0);
  uintptr_t peer_socket_ = ~uintptr_t(0);
  std::mutex send_mutex_;
  std::unique_ptr<Crypto> crypto_;
};
