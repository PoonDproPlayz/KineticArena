#include "LanSession.h"

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <winhttp.h>
#include <bcrypt.h>
#include <rtc/rtc.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <deque>
#include <limits>
#include <stdexcept>
#include <variant>

namespace {
constexpr uintptr_t invalid_socket_value = ~uintptr_t(0);
constexpr uint64_t max_package_bytes = 512ull * 1024ull * 1024ull;
constexpr uint32_t max_wire_frame = uint32_t(max_package_bytes + 64);
constexpr unsigned char message_bundle = 1;
constexpr unsigned char message_ready = 2;
constexpr unsigned char message_input = 3;
constexpr unsigned char message_snapshot = 4;
constexpr size_t max_rtc_packet_bytes = 24 * 1024;
constexpr size_t max_rtc_queue_bytes = 8 * 1024 * 1024;
constexpr size_t max_rtc_buffered_bytes = 1024 * 1024;
using json = nlohmann::json;

void Wipe(void* memory, size_t size) {
  volatile unsigned char* bytes = static_cast<volatile unsigned char*>(memory);
  for (size_t i = 0; i < size; ++i) bytes[i] = 0;
}

bool SendAll(SOCKET socket, const unsigned char* data, size_t size) {
  while (size) {
    const int chunk = int(std::min<size_t>(size, size_t(std::numeric_limits<int>::max())));
    const int sent = send(socket, reinterpret_cast<const char*>(data), chunk, 0);
    if (sent <= 0) return false;
    data += sent;
    size -= size_t(sent);
  }
  return true;
}

bool ReceiveAll(SOCKET socket, unsigned char* data, size_t size) {
  while (size) {
    const int chunk = int(std::min<size_t>(size, size_t(std::numeric_limits<int>::max())));
    const int received = recv(socket, reinterpret_cast<char*>(data), chunk, 0);
    if (received <= 0) return false;
    data += received;
    size -= size_t(received);
  }
  return true;
}

void AppendU32(std::vector<unsigned char>& bytes, uint32_t value) {
  for (int i = 0; i < 4; ++i) bytes.push_back(static_cast<unsigned char>(value >> (8 * i)));
}

void AppendU64(std::vector<unsigned char>& bytes, uint64_t value) {
  for (int i = 0; i < 8; ++i) bytes.push_back(static_cast<unsigned char>(value >> (8 * i)));
}

uint32_t ReadU32(const unsigned char* bytes) {
  return uint32_t(bytes[0]) | (uint32_t(bytes[1]) << 8) |
    (uint32_t(bytes[2]) << 16) | (uint32_t(bytes[3]) << 24);
}

uint64_t ReadU64(const unsigned char* bytes) {
  uint64_t value = 0;
  for (int i = 0; i < 8; ++i) value |= uint64_t(bytes[i]) << (8 * i);
  return value;
}

void AppendDouble(std::vector<unsigned char>& bytes, double value) {
  unsigned char raw[sizeof(value)];
  std::memcpy(raw, &value, sizeof(value));
  bytes.insert(bytes.end(), raw, raw + sizeof(value));
}

double ReadDouble(const unsigned char* bytes) {
  double value = 0.0;
  std::memcpy(&value, bytes, sizeof(value));
  return value;
}

std::vector<unsigned char> Message(unsigned char type,
                                  const std::vector<unsigned char>& payload = {}) {
  std::vector<unsigned char> message;
  message.reserve(payload.size() + 1);
  message.push_back(type);
  message.insert(message.end(), payload.begin(), payload.end());
  return message;
}

std::wstring WidenUtf8(const std::string& value) {
  if (value.empty()) return {};
  const int length = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS,
    value.data(), int(value.size()), nullptr, 0);
  if (length <= 0) throw std::runtime_error("The online service URL is not valid UTF-8.");
  std::wstring result(size_t(length), L'\0');
  if (!MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, value.data(),
      int(value.size()), result.data(), length))
    throw std::runtime_error("Windows could not read the online service URL.");
  return result;
}

std::string HttpPostJson(const std::string& url, const std::string& body) {
  const std::wstring wide_url = WidenUtf8(url);
  URL_COMPONENTS parts{};
  parts.dwStructSize = sizeof(parts);
  parts.dwHostNameLength = DWORD(-1);
  parts.dwUrlPathLength = DWORD(-1);
  parts.dwExtraInfoLength = DWORD(-1);
  if (!WinHttpCrackUrl(wide_url.c_str(), 0, 0, &parts) || !parts.lpszHostName ||
      parts.dwHostNameLength == 0)
    throw std::runtime_error("The online service URL is invalid.");

  const std::wstring host(parts.lpszHostName, parts.dwHostNameLength);
  std::wstring path(parts.lpszUrlPath, parts.dwUrlPathLength);
  if (parts.lpszExtraInfo && parts.dwExtraInfoLength)
    path.append(parts.lpszExtraInfo, parts.dwExtraInfoLength);
  if (path.empty()) path = L"/";
  const bool secure = parts.nScheme == INTERNET_SCHEME_HTTPS;
  if (!secure && parts.nScheme != INTERNET_SCHEME_HTTP)
    throw std::runtime_error("The online service must use HTTPS.");

  HINTERNET session = WinHttpOpen(L"KineticArena/1.0",
    WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY, WINHTTP_NO_PROXY_NAME,
    WINHTTP_NO_PROXY_BYPASS, 0);
  if (!session) throw std::runtime_error("Windows could not open the online service connection.");
  WinHttpSetTimeouts(session, 10000, 10000, 10000, 15000);
  HINTERNET connection = WinHttpConnect(session, host.c_str(), parts.nPort, 0);
  if (!connection) {
    WinHttpCloseHandle(session);
    throw std::runtime_error("Could not reach the online signaling service.");
  }
  HINTERNET request = WinHttpOpenRequest(connection, L"POST", path.c_str(), nullptr,
    WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES,
    secure ? WINHTTP_FLAG_SECURE : 0);
  if (!request) {
    WinHttpCloseHandle(connection);
    WinHttpCloseHandle(session);
    throw std::runtime_error("Windows could not create the signaling request.");
  }
  const wchar_t headers[] = L"Content-Type: application/json\r\n";
  const BOOL sent = WinHttpSendRequest(request, headers, DWORD(-1),
    const_cast<char*>(body.data()), DWORD(body.size()), DWORD(body.size()), 0);
  const BOOL received = sent && WinHttpReceiveResponse(request, nullptr);
  if (!received) {
    WinHttpCloseHandle(request);
    WinHttpCloseHandle(connection);
    WinHttpCloseHandle(session);
    throw std::runtime_error("Could not create an online room. Check your internet connection and Worker URL.");
  }

  DWORD status = 0;
  DWORD status_size = sizeof(status);
  WinHttpQueryHeaders(request, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER,
    WINHTTP_HEADER_NAME_BY_INDEX, &status, &status_size, WINHTTP_NO_HEADER_INDEX);
  std::string response;
  for (;;) {
    DWORD available = 0;
    if (!WinHttpQueryDataAvailable(request, &available) || available == 0) break;
    if (response.size() + available > 64 * 1024) {
      WinHttpCloseHandle(request);
      WinHttpCloseHandle(connection);
      WinHttpCloseHandle(session);
      throw std::runtime_error("The signaling service returned an oversized response.");
    }
    const size_t offset = response.size();
    response.resize(offset + available);
    DWORD read = 0;
    if (!WinHttpReadData(request, response.data() + offset, available, &read)) {
      response.resize(offset);
      break;
    }
    response.resize(offset + read);
    if (read == 0) break;
  }
  WinHttpCloseHandle(request);
  WinHttpCloseHandle(connection);
  WinHttpCloseHandle(session);
  if (status < 200 || status >= 300) {
    try {
      const auto parsed = json::parse(response);
      const std::string detail = parsed.value("error", "");
      if (!detail.empty()) throw std::runtime_error("Online room setup failed: " + detail);
    } catch (const json::exception&) {
      // Use a useful generic message when the service did not return JSON.
    }
    throw std::runtime_error("Online room setup failed (HTTP " + std::to_string(status) + ").");
  }
  return response;
}

std::string TrimTrailingSlashes(std::string value) {
  while (!value.empty() && value.back() == '/') value.pop_back();
  return value;
}

std::string ToWebSocketUrl(std::string url) {
  if (url.rfind("https://", 0) == 0) return "wss://" + url.substr(8);
  if (url.rfind("http://", 0) == 0) return "ws://" + url.substr(7);
  throw std::runtime_error("The signaling service URL must start with https://.");
}

bool IsToken(const std::string& value, size_t minimum, size_t maximum) {
  return value.size() >= minimum && value.size() <= maximum &&
    std::all_of(value.begin(), value.end(), [](unsigned char character) {
      return (character >= 'a' && character <= 'z') ||
             (character >= 'A' && character <= 'Z') ||
             (character >= '0' && character <= '9') || character == '-' || character == '_';
    });
}

bool ParseWanInviteCode(const std::string& invite, std::string& worker_url,
                        std::string& room_id, std::string& guest_token,
                        std::string& passphrase) {
  std::string code = invite;
  worker_url.clear();
  const size_t separator = code.find('|');
  if (separator != std::string::npos) {
    worker_url = TrimTrailingSlashes(code.substr(0, separator));
    code.erase(0, separator + 1);
  }
  const size_t first = code.find('.');
  const size_t second = first == std::string::npos ? first : code.find('.', first + 1);
  if (first == std::string::npos || second == std::string::npos ||
      code.find('.', second + 1) != std::string::npos) return false;
  room_id = code.substr(0, first);
  guest_token = code.substr(first + 1, second - first - 1);
  passphrase = code.substr(second + 1);
  return (worker_url.empty() || worker_url.rfind("https://", 0) == 0) &&
         IsToken(room_id, 20, 128) && IsToken(guest_token, 40, 64) &&
         passphrase.size() >= 16 && passphrase.size() <= 256;
}

void AppendU32BigEndian(unsigned char* destination, uint32_t value) {
  destination[0] = static_cast<unsigned char>(value >> 24);
  destination[1] = static_cast<unsigned char>(value >> 16);
  destination[2] = static_cast<unsigned char>(value >> 8);
  destination[3] = static_cast<unsigned char>(value);
}

uint32_t ReadU32BigEndian(const unsigned char* source) {
  return (uint32_t(source[0]) << 24) | (uint32_t(source[1]) << 16) |
    (uint32_t(source[2]) << 8) | uint32_t(source[3]);
}
}  // namespace

struct LanSession::Crypto {
  BCRYPT_ALG_HANDLE aes = nullptr;
  BCRYPT_ALG_HANDLE sha = nullptr;
  BCRYPT_KEY_HANDLE key = nullptr;
  std::vector<unsigned char> key_object;
  std::array<unsigned char, 8> send_prefix{};
  std::array<unsigned char, 8> receive_prefix{};
  uint32_t send_sequence = 0;
  uint32_t receive_sequence = 0;
  bool have_receive_prefix = false;

  ~Crypto() {
    if (key) BCryptDestroyKey(key);
    Wipe(key_object.data(), key_object.size());
    key_object.clear();
    if (aes) BCryptCloseAlgorithmProvider(aes, 0);
    if (sha) BCryptCloseAlgorithmProvider(sha, 0);
    Wipe(send_prefix.data(), send_prefix.size());
    Wipe(receive_prefix.data(), receive_prefix.size());
  }

  bool Initialize(const std::string& passphrase, std::string& error) {
    if (passphrase.size() < 16 || passphrase.size() > 256) {
      error = "Use a session key between 16 and 256 characters.";
      return false;
    }
    NTSTATUS status = BCryptOpenAlgorithmProvider(&sha, BCRYPT_SHA256_ALGORITHM,
                                                   nullptr, 0);
    if (status < 0) { error = "Windows could not initialize SHA-256."; return false; }
    ULONG object_size = 0, returned = 0;
    status = BCryptGetProperty(sha, BCRYPT_OBJECT_LENGTH,
      reinterpret_cast<PUCHAR>(&object_size), sizeof(object_size), &returned, 0);
    if (status < 0 || object_size == 0) {
      error = "Windows could not query SHA-256."; return false;
    }
    std::vector<unsigned char> hash_object(object_size);
    BCRYPT_HASH_HANDLE hash = nullptr;
    status = BCryptCreateHash(sha, &hash, hash_object.data(), object_size,
                              nullptr, 0, 0);
    std::array<unsigned char, 32> digest{};
    if (status >= 0)
      status = BCryptHashData(hash,
        reinterpret_cast<PUCHAR>(const_cast<char*>(passphrase.data())),
        ULONG(passphrase.size()), 0);
    if (status >= 0)
      status = BCryptFinishHash(hash, digest.data(), ULONG(digest.size()), 0);
    if (hash) BCryptDestroyHash(hash);
    Wipe(hash_object.data(), hash_object.size());
    if (status < 0) {
      Wipe(digest.data(), digest.size());
      error = "Windows could not derive the session encryption key.";
      return false;
    }

    status = BCryptOpenAlgorithmProvider(&aes, BCRYPT_AES_ALGORITHM, nullptr, 0);
    if (status >= 0)
      status = BCryptSetProperty(aes, BCRYPT_CHAINING_MODE,
        reinterpret_cast<PUCHAR>(const_cast<wchar_t*>(BCRYPT_CHAIN_MODE_GCM)),
        ULONG(sizeof(BCRYPT_CHAIN_MODE_GCM)), 0);
    if (status >= 0) {
      status = BCryptGetProperty(aes, BCRYPT_OBJECT_LENGTH,
        reinterpret_cast<PUCHAR>(&object_size), sizeof(object_size), &returned, 0);
    }
    key_object.resize(object_size);
    if (status >= 0)
      status = BCryptGenerateSymmetricKey(aes, &key, key_object.data(), object_size,
                                          digest.data(), ULONG(digest.size()), 0);
    Wipe(digest.data(), digest.size());
    if (status < 0) { error = "Windows could not initialize AES-GCM."; return false; }
    status = BCryptGenRandom(nullptr, send_prefix.data(), ULONG(send_prefix.size()),
                             BCRYPT_USE_SYSTEM_PREFERRED_RNG);
    if (status < 0) { error = "Windows could not create a unique session nonce."; return false; }
    return true;
  }

  bool Encrypt(const std::vector<unsigned char>& plaintext,
               std::vector<unsigned char>& sealed) {
    if (!key || plaintext.size() > ULONG_MAX || send_sequence == UINT32_MAX) return false;
    std::array<unsigned char, 12> nonce{};
    std::copy(send_prefix.begin(), send_prefix.end(), nonce.begin());
    const uint32_t sequence = ++send_sequence;
    for (int i = 0; i < 4; ++i) nonce[8 + i] = static_cast<unsigned char>(sequence >> (8 * i));
    std::vector<unsigned char> ciphertext(plaintext.size());
    std::array<unsigned char, 16> tag{};
    BCRYPT_AUTHENTICATED_CIPHER_MODE_INFO auth;
    BCRYPT_INIT_AUTH_MODE_INFO(auth);
    auth.pbNonce = nonce.data();
    auth.cbNonce = ULONG(nonce.size());
    auth.pbTag = tag.data();
    auth.cbTag = ULONG(tag.size());
    ULONG written = 0;
    const NTSTATUS status = BCryptEncrypt(key,
      const_cast<PUCHAR>(plaintext.data()), ULONG(plaintext.size()), &auth, nullptr, 0,
      ciphertext.data(), ULONG(ciphertext.size()), &written, 0);
    if (status < 0 || written != ciphertext.size()) return false;
    sealed.clear();
    sealed.reserve(nonce.size() + tag.size() + ciphertext.size());
    sealed.insert(sealed.end(), nonce.begin(), nonce.end());
    sealed.insert(sealed.end(), tag.begin(), tag.end());
    sealed.insert(sealed.end(), ciphertext.begin(), ciphertext.end());
    Wipe(ciphertext.data(), ciphertext.size());
    Wipe(tag.data(), tag.size());
    return true;
  }

  bool Decrypt(const std::vector<unsigned char>& sealed,
               std::vector<unsigned char>& plaintext) {
    constexpr size_t nonce_size = 12, tag_size = 16;
    if (!key || sealed.size() < nonce_size + tag_size ||
        sealed.size() - nonce_size - tag_size > ULONG_MAX) return false;
    const auto* nonce = sealed.data();
    const uint32_t sequence = ReadU32(nonce + 8);
    if (sequence != receive_sequence + 1 || sequence == 0) return false;
    if (have_receive_prefix && !std::equal(receive_prefix.begin(), receive_prefix.end(), nonce))
      return false;
    std::array<unsigned char, 16> tag{};
    std::copy(sealed.begin() + nonce_size, sealed.begin() + nonce_size + tag_size, tag.begin());
    const size_t cipher_size = sealed.size() - nonce_size - tag_size;
    plaintext.resize(cipher_size);
    BCRYPT_AUTHENTICATED_CIPHER_MODE_INFO auth;
    BCRYPT_INIT_AUTH_MODE_INFO(auth);
    auth.pbNonce = const_cast<PUCHAR>(nonce);
    auth.cbNonce = ULONG(nonce_size);
    auth.pbTag = tag.data();
    auth.cbTag = ULONG(tag.size());
    ULONG written = 0;
    const NTSTATUS status = BCryptDecrypt(key,
      const_cast<PUCHAR>(sealed.data() + nonce_size + tag_size), ULONG(cipher_size),
      &auth, nullptr, 0, plaintext.data(), ULONG(plaintext.size()), &written, 0);
    Wipe(tag.data(), tag.size());
    if (status < 0 || written != cipher_size) {
      Wipe(plaintext.data(), plaintext.size());
      plaintext.clear();
      return false;
    }
    if (!have_receive_prefix) {
      std::copy(nonce, nonce + receive_prefix.size(), receive_prefix.begin());
      have_receive_prefix = true;
    }
    receive_sequence = sequence;
    return true;
  }
};

LanSession::LanSession() = default;
LanSession::~LanSession() { Stop(); }

bool LanSession::GeneratePassphrase(std::string& passphrase) {
  std::array<unsigned char, 16> random{};
  if (BCryptGenRandom(nullptr, random.data(), ULONG(random.size()),
                      BCRYPT_USE_SYSTEM_PREFERRED_RNG) < 0) return false;
  constexpr char hex[] = "0123456789abcdef";
  passphrase.clear();
  passphrase.reserve(random.size() * 2);
  for (unsigned char value : random) {
    passphrase.push_back(hex[value >> 4]);
    passphrase.push_back(hex[value & 15]);
  }
  Wipe(random.data(), random.size());
  return true;
}

bool LanSession::StartHost(uint16_t port, std::vector<unsigned char> local_package,
                           const std::string& passphrase, std::string& error) {
  Stop();
  if (local_package.empty() || local_package.size() > max_package_bytes) {
    error = "Load a bot bundle smaller than 512 MiB before hosting.";
    return false;
  }
  WSADATA wsa{};
  if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
    error = "Windows networking could not start.";
    return false;
  }
  stopping_ = false;
  bound_port_ = 0;
  wan_transport_ = false;
  ready_requested_ = false;
  remote_package_.clear();
  snapshot_available_ = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    invite_code_.clear();
  }
  role_ = Role::Host;
  SetState(State::Starting);
  try {
    worker_ = std::thread(&LanSession::Worker, this, std::string(), port,
                          std::move(local_package), passphrase,
                          std::string(), std::string());
    return true;
  } catch (const std::exception& exception) {
    WSACleanup();
    role_ = Role::None;
    error = exception.what();
    SetState(State::Failed, error);
    return false;
  }
}

bool LanSession::StartClient(const std::string& address, uint16_t port,
                             std::vector<unsigned char> local_package,
                             const std::string& passphrase, std::string& error) {
  Stop();
  if (address.empty() || local_package.empty() || local_package.size() > max_package_bytes) {
    error = "Enter the host address and load a bot bundle smaller than 512 MiB.";
    return false;
  }
  WSADATA wsa{};
  if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
    error = "Windows networking could not start.";
    return false;
  }
  stopping_ = false;
  bound_port_ = port;
  wan_transport_ = false;
  ready_requested_ = false;
  remote_package_.clear();
  snapshot_available_ = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    invite_code_.clear();
  }
  role_ = Role::Client;
  SetState(State::Starting);
  try {
    worker_ = std::thread(&LanSession::Worker, this, address, port,
                          std::move(local_package), passphrase,
                          std::string(), std::string());
    return true;
  } catch (const std::exception& exception) {
    WSACleanup();
    role_ = Role::None;
    error = exception.what();
    SetState(State::Failed, error);
    return false;
  }
}

bool LanSession::StartWanHost(const std::string& signaling_url,
                              std::vector<unsigned char> local_package,
                              const std::string& passphrase, std::string& error) {
  Stop();
  if (TrimTrailingSlashes(signaling_url).rfind("https://", 0) != 0 ||
      local_package.empty() || local_package.size() > max_package_bytes ||
      passphrase.size() < 16 || passphrase.size() > 256) {
    error = "Enter a valid HTTPS Worker URL, a session key, and load a bot bundle smaller than 512 MiB.";
    return false;
  }
  WSADATA wsa{};
  if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
    error = "Windows networking could not start.";
    return false;
  }
  stopping_ = false;
  bound_port_ = 0;
  wan_transport_ = true;
  ready_requested_ = false;
  remote_package_.clear();
  snapshot_available_ = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    invite_code_.clear();
  }
  role_ = Role::Host;
  SetState(State::Starting);
  try {
    worker_ = std::thread(&LanSession::Worker, this, std::string(), uint16_t(0),
      std::move(local_package), passphrase, TrimTrailingSlashes(signaling_url), std::string());
    return true;
  } catch (const std::exception& exception) {
    WSACleanup();
    role_ = Role::None;
    error = exception.what();
    SetState(State::Failed, error);
    return false;
  }
}

bool LanSession::StartWanClient(const std::string& signaling_url,
                                const std::string& invite_code,
                                std::vector<unsigned char> local_package,
                                std::string& error) {
  Stop();
  std::string code_worker_url, room_id, guest_token, passphrase;
  if (!ParseWanInviteCode(invite_code, code_worker_url, room_id, guest_token,
                          passphrase) ||
      (code_worker_url.empty() &&
       TrimTrailingSlashes(signaling_url).rfind("https://", 0) != 0) ||
      local_package.empty() || local_package.size() > max_package_bytes) {
    error = "Enter the full online invite code and load a bot bundle smaller than 512 MiB.";
    return false;
  }
  WSADATA wsa{};
  if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
    Wipe(passphrase.data(), passphrase.size());
    error = "Windows networking could not start.";
    return false;
  }
  stopping_ = false;
  bound_port_ = 0;
  wan_transport_ = true;
  ready_requested_ = false;
  remote_package_.clear();
  snapshot_available_ = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    invite_code_.clear();
  }
  role_ = Role::Client;
  SetState(State::Starting);
  try {
    worker_ = std::thread(&LanSession::Worker, this, std::string(), uint16_t(0),
      std::move(local_package), std::move(passphrase),
      code_worker_url.empty() ? TrimTrailingSlashes(signaling_url) : code_worker_url,
      invite_code);
    return true;
  } catch (const std::exception& exception) {
    WSACleanup();
    role_ = Role::None;
    Wipe(passphrase.data(), passphrase.size());
    error = exception.what();
    SetState(State::Failed, error);
    return false;
  }
}

void LanSession::SetState(State state, const std::string& error) {
  std::lock_guard<std::mutex> lock(state_mutex_);
  state_ = state;
  if (!error.empty()) error_ = error;
  ready_cv_.notify_all();
}

LanSession::State LanSession::GetState() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return state_;
}

std::string LanSession::Error() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return error_;
}

std::string LanSession::InviteCode() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return invite_code_;
}

bool LanSession::TakeRemotePackage(std::vector<unsigned char>& package) {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (state_ != State::PackageReady || remote_package_.empty()) return false;
  package = std::move(remote_package_);
  return true;
}

void LanSession::MarkReady() {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (state_ != State::PackageReady) return;
  ready_requested_ = true;
  state_ = State::Ready;
  ready_cv_.notify_all();
}

LanSession::Input LanSession::LatestRemoteInput() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (remote_input_time_ == std::chrono::steady_clock::time_point{} ||
      std::chrono::steady_clock::now() - remote_input_time_ >
        std::chrono::milliseconds(250)) return {};
  return remote_input_;
}

bool LanSession::TakeLatestSnapshot(Snapshot& snapshot) {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!snapshot_available_) return false;
  snapshot = std::move(snapshot_);
  snapshot_ = {};
  snapshot_available_ = false;
  return true;
}

void LanSession::CloseSockets() {
  SOCKET listen_socket = INVALID_SOCKET;
  SOCKET peer_socket = INVALID_SOCKET;
  {
    std::lock_guard<std::mutex> lock(socket_mutex_);
    if (listen_socket_ != invalid_socket_value) {
      listen_socket = SOCKET(listen_socket_);
      listen_socket_ = invalid_socket_value;
    }
    if (peer_socket_ != invalid_socket_value) {
      peer_socket = SOCKET(peer_socket_);
      peer_socket_ = invalid_socket_value;
    }
  }
  if (listen_socket != INVALID_SOCKET) {
    shutdown(listen_socket, SD_BOTH);
    closesocket(listen_socket);
  }
  if (peer_socket != INVALID_SOCKET) {
    shutdown(peer_socket, SD_BOTH);
    closesocket(peer_socket);
  }
}

void LanSession::Stop() {
  stopping_ = true;
  ready_cv_.notify_all();
  rtc_cv_.notify_all();
  CloseSockets();
  std::shared_ptr<rtc::DataChannel> data_channel;
  std::shared_ptr<rtc::PeerConnection> peer_connection;
  std::shared_ptr<rtc::WebSocket> signaling_socket;
  {
    std::lock_guard<std::mutex> lock(rtc_mutex_);
    data_channel = data_channel_;
    peer_connection = peer_connection_;
    signaling_socket = signaling_socket_;
    data_channel_open_ = false;
    signaling_closed_ = true;
  }
  if (data_channel) data_channel->close();
  if (peer_connection) peer_connection->close();
  if (signaling_socket) signaling_socket->close();
  if (worker_.joinable()) worker_.join();
  {
    std::lock_guard<std::mutex> lock(send_mutex_);
    crypto_.reset();
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    Wipe(remote_package_.data(), remote_package_.size());
    remote_package_.clear();
    remote_input_ = {};
    remote_input_time_ = {};
    snapshot_ = {};
    snapshot_available_ = false;
    ready_requested_ = false;
    invite_code_.clear();
    error_.clear();
    state_ = State::Stopped;
  }
  {
    std::lock_guard<std::mutex> lock(rtc_mutex_);
    data_channel_.reset();
    peer_connection_.reset();
    signaling_socket_.reset();
    signaling_open_ = false;
    data_channel_open_ = false;
    signaling_closed_ = false;
    signaling_messages_.clear();
    rtc_packets_.clear();
    rtc_packet_bytes_ = 0;
    signaling_error_.clear();
  }
  bound_port_ = 0;
  role_ = Role::None;
  wan_transport_ = false;
}

bool LanSession::SendFrame(const std::vector<unsigned char>& plaintext) {
  if (plaintext.empty() || plaintext.size() > max_package_bytes + 1) return false;
  std::lock_guard<std::mutex> send_lock(send_mutex_);
  if (!crypto_) return false;
  std::vector<unsigned char> encrypted;
  if (!crypto_->Encrypt(plaintext, encrypted) || encrypted.size() > max_wire_frame) return false;
  if (wan_transport_) {
    std::shared_ptr<rtc::DataChannel> channel;
    {
      std::lock_guard<std::mutex> lock(rtc_mutex_);
      channel = data_channel_;
    }
    if (!channel || !channel->isOpen()) return false;
    const uint32_t total = uint32_t(encrypted.size());
    for (size_t offset = 0; offset < encrypted.size();) {
      if (stopping_) return false;
      while (channel->bufferedAmount() > max_rtc_buffered_bytes && !stopping_)
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      if (!channel->isOpen()) return false;
      const size_t count = std::min(max_rtc_packet_bytes, encrypted.size() - offset);
      std::vector<unsigned char> packet(8 + count);
      AppendU32BigEndian(packet.data(), total);
      AppendU32BigEndian(packet.data() + 4, uint32_t(offset));
      std::memcpy(packet.data() + 8, encrypted.data() + offset, count);
      if (!channel->send(reinterpret_cast<const rtc::byte*>(packet.data()), packet.size()))
        return false;
      offset += count;
    }
    Wipe(encrypted.data(), encrypted.size());
    return true;
  }
  SOCKET socket = INVALID_SOCKET;
  {
    std::lock_guard<std::mutex> lock(socket_mutex_);
    if (peer_socket_ != invalid_socket_value) socket = SOCKET(peer_socket_);
  }
  if (socket == INVALID_SOCKET) return false;
  const uint32_t length = uint32_t(encrypted.size());
  const unsigned char header[4] = {
    static_cast<unsigned char>(length >> 24), static_cast<unsigned char>(length >> 16),
    static_cast<unsigned char>(length >> 8), static_cast<unsigned char>(length)};
  return SendAll(socket, header, sizeof(header)) &&
         SendAll(socket, encrypted.data(), encrypted.size());
}

bool LanSession::ReceiveFrame(std::vector<unsigned char>& plaintext) {
  if (wan_transport_) {
    if (!crypto_) return false;
    std::vector<unsigned char> encrypted;
    uint32_t expected = 0;
    while (!stopping_) {
      std::vector<unsigned char> packet;
      if (!WaitForRtcPacket(packet)) return false;
      if (packet.size() <= 8 || packet.size() > 8 + max_rtc_packet_bytes) return false;
      const uint32_t packet_total = ReadU32BigEndian(packet.data());
      const uint32_t offset = ReadU32BigEndian(packet.data() + 4);
      const size_t count = packet.size() - 8;
      if (packet_total < 28 || packet_total > max_wire_frame ||
          offset > packet_total || offset != encrypted.size() ||
          count > packet_total - offset ||
          (expected != 0 && expected != packet_total)) {
        Wipe(packet.data(), packet.size());
        return false;
      }
      if (expected == 0) {
        if (offset != 0) return false;
        expected = packet_total;
        encrypted.reserve(expected);
      }
      encrypted.insert(encrypted.end(), packet.begin() + 8, packet.end());
      Wipe(packet.data(), packet.size());
      if (encrypted.size() == expected) {
        const bool opened = crypto_->Decrypt(encrypted, plaintext);
        Wipe(encrypted.data(), encrypted.size());
        return opened;
      }
    }
    Wipe(encrypted.data(), encrypted.size());
    return false;
  }
  SOCKET socket = INVALID_SOCKET;
  {
    std::lock_guard<std::mutex> lock(socket_mutex_);
    if (peer_socket_ != invalid_socket_value) socket = SOCKET(peer_socket_);
  }
  if (socket == INVALID_SOCKET || !crypto_) return false;
  unsigned char header[4]{};
  if (!ReceiveAll(socket, header, sizeof(header))) return false;
  const uint32_t length = (uint32_t(header[0]) << 24) | (uint32_t(header[1]) << 16) |
    (uint32_t(header[2]) << 8) | uint32_t(header[3]);
  if (length < 28 || length > max_wire_frame) return false;
  std::vector<unsigned char> encrypted(length);
  if (!ReceiveAll(socket, encrypted.data(), encrypted.size())) return false;
  return crypto_->Decrypt(encrypted, plaintext);
}

void LanSession::QueueSignal(std::string message) {
  std::lock_guard<std::mutex> lock(rtc_mutex_);
  if (message.size() > 16 * 1024 || signaling_messages_.size() >= 64) {
    signaling_error_ = "The signaling service sent too many or oversized messages.";
  } else {
    signaling_messages_.push_back(std::move(message));
  }
  rtc_cv_.notify_all();
}

bool LanSession::WaitForSignal(std::string& message,
                               std::chrono::milliseconds timeout) {
  std::unique_lock<std::mutex> lock(rtc_mutex_);
  rtc_cv_.wait_for(lock, timeout, [&] {
    return stopping_ || !signaling_messages_.empty() || !signaling_error_.empty() ||
      signaling_closed_;
  });
  if (signaling_messages_.empty()) return false;
  message = std::move(signaling_messages_.front());
  signaling_messages_.pop_front();
  return true;
}

bool LanSession::SendSignal(const std::string& message) {
  std::shared_ptr<rtc::WebSocket> socket;
  {
    std::lock_guard<std::mutex> lock(rtc_mutex_);
    socket = signaling_socket_;
  }
  if (!socket || !socket->isOpen()) return false;
  return socket->send(message);
}

void LanSession::AttachDataChannel(const std::shared_ptr<rtc::DataChannel>& channel) {
  if (!channel || channel->label() != "kineticarena-v1") {
    if (channel) channel->close();
    return;
  }
  {
    std::lock_guard<std::mutex> lock(rtc_mutex_);
    data_channel_ = channel;
  }
  channel->onOpen([this] {
    {
      std::lock_guard<std::mutex> lock(rtc_mutex_);
      data_channel_open_ = true;
    }
    rtc_cv_.notify_all();
  });
  channel->onClosed([this] {
    {
      std::lock_guard<std::mutex> lock(rtc_mutex_);
      data_channel_open_ = false;
      if (!stopping_ && signaling_error_.empty())
        signaling_error_ = "The direct WebRTC data channel closed.";
    }
    rtc_cv_.notify_all();
  });
  channel->onError([this](std::string error) {
    {
      std::lock_guard<std::mutex> lock(rtc_mutex_);
      if (!stopping_ && signaling_error_.empty())
        signaling_error_ = "WebRTC data channel error: " + error;
    }
    rtc_cv_.notify_all();
  });
  channel->onMessage([this](rtc::message_variant message) {
    const auto* bytes = std::get_if<rtc::binary>(&message);
    if (!bytes) {
      {
        std::lock_guard<std::mutex> lock(rtc_mutex_);
        if (!stopping_ && signaling_error_.empty())
          signaling_error_ = "Received a non-binary packet on the game data channel.";
      }
      rtc_cv_.notify_all();
      return;
    }
    std::vector<unsigned char> packet(bytes->size());
    for (size_t i = 0; i < bytes->size(); ++i)
      packet[i] = std::to_integer<unsigned char>((*bytes)[i]);
    QueueRtcPacket(std::move(packet));
  });
}

void LanSession::QueueRtcPacket(std::vector<unsigned char> packet) {
  std::lock_guard<std::mutex> lock(rtc_mutex_);
  if (packet.size() > max_rtc_queue_bytes -
      std::min(rtc_packet_bytes_, max_rtc_queue_bytes)) {
    if (signaling_error_.empty())
      signaling_error_ = "The peer sent data faster than the simulator could receive it.";
    rtc_cv_.notify_all();
    return;
  }
  rtc_packet_bytes_ += packet.size();
  rtc_packets_.push_back(std::move(packet));
  rtc_cv_.notify_all();
}

bool LanSession::WaitForRtcPacket(std::vector<unsigned char>& packet) {
  std::unique_lock<std::mutex> lock(rtc_mutex_);
  while (!stopping_) {
    rtc_cv_.wait_for(lock, std::chrono::milliseconds(250), [&] {
      return stopping_ || !rtc_packets_.empty() || !signaling_error_.empty() ||
        (signaling_closed_ && !data_channel_open_);
    });
    if (stopping_) return false;
    if (!signaling_error_.empty()) {
      const std::string error = signaling_error_;
      lock.unlock();
      SetState(State::Failed, error);
      return false;
    }
    if (!rtc_packets_.empty()) {
      packet = std::move(rtc_packets_.front());
      rtc_packet_bytes_ -= packet.size();
      rtc_packets_.pop_front();
      rtc_cv_.notify_all();
      return true;
    }
    if (signaling_closed_ && !data_channel_open_) {
      lock.unlock();
      SetState(State::Failed, "The peer disconnected from the WebRTC data channel.");
      return false;
    }
  }
  return false;
}

bool LanSession::SendInput(const Input& input) {
  if (GetState() != State::Connected) return false;
  std::vector<unsigned char> payload;
  payload.reserve(1 + sizeof(float) * 3);
  payload.push_back(message_input);
  const float throttle = std::clamp(input.throttle, -1.0f, 1.0f);
  const float turn = std::clamp(input.turn, -1.0f, 1.0f);
  const float weapon = std::clamp(input.weapon, 0.0f, 1.0f);
  for (float value : {throttle, turn, weapon}) {
    unsigned char bytes[sizeof(value)];
    std::memcpy(bytes, &value, sizeof(value));
    payload.insert(payload.end(), bytes, bytes + sizeof(value));
  }
  return SendFrame(payload);
}

bool LanSession::SendSnapshot(double time, const double* qpos, int nq,
                              const double* qvel, int nv) {
  if (GetRole() != Role::Host || GetState() != State::Connected || !qpos || !qvel ||
      nq < 0 || nv < 0 || nq > 1000000 || nv > 1000000 || !std::isfinite(time))
    return false;
  const uint64_t size = 1 + sizeof(double) + 8ull +
    uint64_t(nq + nv) * sizeof(double);
  if (size > max_package_bytes) return false;
  std::vector<unsigned char> payload;
  payload.reserve(size_t(size));
  payload.push_back(message_snapshot);
  AppendDouble(payload, time);
  AppendU32(payload, uint32_t(nq));
  AppendU32(payload, uint32_t(nv));
  for (int i = 0; i < nq; ++i) AppendDouble(payload, qpos[i]);
  for (int i = 0; i < nv; ++i) AppendDouble(payload, qvel[i]);
  return SendFrame(payload);
}

void LanSession::WanWorker(std::string signaling_url, std::string invite_code,
                           std::string passphrase) {
  if (signaling_url.empty()) throw std::runtime_error("Enter the deployed Cloudflare Worker URL.");
  std::string room_id, room_token, room_signal_url;
  if (role_ == Role::Host) {
    signaling_url = TrimTrailingSlashes(signaling_url);
    const json room = json::parse(HttpPostJson(signaling_url + "/v1/rooms", "{}"));
    room_id = room.at("roomId").get<std::string>();
    room_token = room.at("hostToken").get<std::string>();
    const std::string worker_invite = room.at("inviteCode").get<std::string>();
    room_signal_url = room.at("signalingUrl").get<std::string>();
    if (!IsToken(room_id, 20, 128) || !IsToken(room_token, 40, 64) ||
        worker_invite.rfind(room_id + ".", 0) != 0 ||
        room_signal_url.rfind(signaling_url + "/", 0) != 0)
      throw std::runtime_error("The signaling Worker returned an invalid room invitation.");
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      invite_code_ = signaling_url + "|" + worker_invite + "." + passphrase;
    }
    SetState(State::Waiting);
  } else {
    std::string code_worker_url, guest_token;
    if (!ParseWanInviteCode(invite_code, code_worker_url, room_id, guest_token,
                            passphrase))
      throw std::runtime_error("The online invite code is invalid or incomplete.");
    if (!code_worker_url.empty()) signaling_url = code_worker_url;
    room_token = guest_token;
    room_signal_url = TrimTrailingSlashes(signaling_url) +
      "/v1/rooms/" + room_id + "/signal";
  }

  room_signal_url = ToWebSocketUrl(room_signal_url);
  room_signal_url += role_ == Role::Host ? "?role=host" : "?role=guest";
  // libdatachannel's native WebSocket API exposes subprotocols but no custom
  // HTTP headers. Offer the room token as a private WebSocket subprotocol so
  // the signaling Worker can authenticate the upgrade without putting the
  // credential in the URL.
  rtc::WebSocket::Configuration websocket_configuration;
  websocket_configuration.protocols.push_back("kineticarena-auth." + room_token);
  auto socket = std::make_shared<rtc::WebSocket>(websocket_configuration);
  {
    std::lock_guard<std::mutex> lock(rtc_mutex_);
    signaling_socket_ = socket;
    signaling_open_ = false;
    signaling_closed_ = false;
    signaling_error_.clear();
  }
  socket->onOpen([this] {
    {
      std::lock_guard<std::mutex> lock(rtc_mutex_);
      signaling_open_ = true;
    }
    rtc_cv_.notify_all();
  });
  socket->onClosed([this] {
    {
      std::lock_guard<std::mutex> lock(rtc_mutex_);
      signaling_open_ = false;
      signaling_closed_ = true;
      if (!stopping_ && !data_channel_open_ && signaling_error_.empty())
        signaling_error_ = "The online signaling connection closed.";
    }
    rtc_cv_.notify_all();
  });
  socket->onError([this](std::string error) {
    {
      std::lock_guard<std::mutex> lock(rtc_mutex_);
      if (!stopping_ && !data_channel_open_ && signaling_error_.empty())
        signaling_error_ = "The online signaling service failed: " + error;
    }
    rtc_cv_.notify_all();
  });
  socket->onMessage([this](rtc::message_variant message) {
    const auto* text = std::get_if<std::string>(&message);
    if (!text) {
      std::lock_guard<std::mutex> lock(rtc_mutex_);
      signaling_error_ = "The signaling service sent an invalid binary message.";
      rtc_cv_.notify_all();
      return;
    }
    QueueSignal(*text);
  });
  socket->open(room_signal_url);
  Wipe(room_token.data(), room_token.size());
  const auto signaling_deadline = std::chrono::steady_clock::now() +
    std::chrono::seconds(25);
  {
    std::unique_lock<std::mutex> lock(rtc_mutex_);
    while (!signaling_open_ && !signaling_closed_ && signaling_error_.empty() && !stopping_) {
      if (rtc_cv_.wait_until(lock, signaling_deadline) == std::cv_status::timeout) break;
    }
    if (!signaling_open_) {
      const std::string error = signaling_error_.empty()
        ? "Could not connect to the signaling Worker. Check the Worker URL and internet connection."
        : signaling_error_;
      throw std::runtime_error(error);
    }
  }

  bool peer_created = false;
  auto create_peer_connection = [&] {
    if (peer_created) return;
    rtc::Configuration configuration;
    configuration.iceServers.emplace_back("stun:stun.cloudflare.com:3478");
    configuration.disableAutoNegotiation = true;
    configuration.maxMessageSize = 64 * 1024;
    auto peer = std::make_shared<rtc::PeerConnection>(configuration);
    {
      std::lock_guard<std::mutex> lock(rtc_mutex_);
      peer_connection_ = peer;
    }
    peer->onGatheringStateChange([this, weak_peer = std::weak_ptr<rtc::PeerConnection>(peer)](
        rtc::PeerConnection::GatheringState state) {
      if (state != rtc::PeerConnection::GatheringState::Complete) return;
      const auto current = weak_peer.lock();
      if (!current) return;
      const auto description = current->localDescription();
      if (!description) {
        SetState(State::Failed, "WebRTC finished gathering without a local description.");
        return;
      }
      const json message = {
        {"type", "description"},
        {"description", {{"type", description->typeString()},
                         {"sdp", std::string(*description)}}}
      };
      if (!SendSignal(message.dump()) && !stopping_)
        SetState(State::Failed, "Could not send WebRTC negotiation data to the signaling service.");
    });
    peer->onDataChannel([this](std::shared_ptr<rtc::DataChannel> channel) {
      AttachDataChannel(channel);
    });
    peer->onIceStateChange([this](rtc::PeerConnection::IceState state) {
      if (state == rtc::PeerConnection::IceState::Failed && !stopping_)
        SetState(State::Failed,
          "No direct network route was found. This network pair needs a TURN relay or a less restrictive network.");
    });
    peer->onStateChange([this](rtc::PeerConnection::State state) {
      if (state == rtc::PeerConnection::State::Failed && !stopping_)
        SetState(State::Failed,
          "The direct WebRTC connection failed. This free setup has no TURN relay fallback.");
    });
    if (role_ == Role::Host) {
      auto channel = peer->createDataChannel("kineticarena-v1");
      AttachDataChannel(channel);
      peer->setLocalDescription(rtc::Description::Type::Offer);
    }
    peer_created = true;
  };

  const auto peer_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
  bool peer_ready = false;
  bool remote_description_set = false;
  std::vector<rtc::Candidate> pending_candidates;
  while (!stopping_) {
    {
      std::lock_guard<std::mutex> lock(rtc_mutex_);
      if (!signaling_error_.empty()) throw std::runtime_error(signaling_error_);
      if (data_channel_open_) break;
    }
    if (GetState() == State::Failed) {
      const std::string error = Error();
      throw std::runtime_error(error.empty() ? "Direct WebRTC setup failed." : error);
    }
    if (std::chrono::steady_clock::now() >= peer_deadline)
      throw std::runtime_error("Direct WebRTC setup timed out. This network pair may require a TURN relay.");
    std::string incoming;
    if (!WaitForSignal(incoming, std::chrono::milliseconds(100))) continue;
    const json message = json::parse(incoming);
    const std::string type = message.value("type", "");
    if (type == "peer-ready") {
      if (!peer_ready) {
        peer_ready = true;
        SetState(State::Starting);
        create_peer_connection();
      }
    } else if (type == "description") {
      if (!peer_ready) throw std::runtime_error("Received WebRTC negotiation before the peer joined.");
      auto peer = peer_connection_;
      if (!peer) throw std::runtime_error("The WebRTC peer connection was not initialized.");
      const auto& body = message.at("description");
      const std::string description_type = body.at("type").get<std::string>();
      const std::string sdp = body.at("sdp").get<std::string>();
      if (sdp.empty() || sdp.size() > 12 * 1024)
        throw std::runtime_error("The peer sent an invalid WebRTC description.");
      peer->setRemoteDescription(rtc::Description(sdp, description_type));
      remote_description_set = true;
      for (const auto& candidate : pending_candidates) peer->addRemoteCandidate(candidate);
      pending_candidates.clear();
      if (role_ == Role::Client && description_type == "offer")
        peer->setLocalDescription(rtc::Description::Type::Answer);
    } else if (type == "candidate") {
      if (!peer_ready) throw std::runtime_error("Received a network candidate before the peer joined.");
      auto peer = peer_connection_;
      if (!peer) throw std::runtime_error("The WebRTC peer connection was not initialized.");
      const auto& body = message.at("candidate");
      const std::string candidate = body.at("candidate").get<std::string>();
      const std::string mid = body.value("sdpMid", "");
      if (candidate.empty() || candidate.size() > 4 * 1024)
        throw std::runtime_error("The peer sent an invalid network candidate.");
      rtc::Candidate parsed_candidate(candidate, mid);
      if (remote_description_set) peer->addRemoteCandidate(std::move(parsed_candidate));
      else pending_candidates.push_back(std::move(parsed_candidate));
    } else if (type == "leave") {
      throw std::runtime_error("The other player left the online match.");
    }
  }
  if (stopping_) throw std::runtime_error("Session closed during online setup.");
  if (!peer_ready) throw std::runtime_error("The signaling room closed before a player joined.");
  if (!SendSignal(R"({"type":"connected"})"))
    throw std::runtime_error("The signaling service disconnected during WebRTC setup.");
  Wipe(passphrase.data(), passphrase.size());
}

void LanSession::Worker(std::string address, uint16_t port,
                        std::vector<unsigned char> local_package,
                        std::string passphrase, std::string signaling_url,
                        std::string invite_code) {
  std::string failure;
  try {
    crypto_ = std::make_unique<Crypto>();
    if (!crypto_->Initialize(passphrase, failure)) throw std::runtime_error(failure);
    if (wan_transport_) {
      WanWorker(std::move(signaling_url), std::move(invite_code), std::move(passphrase));
    } else {
      Wipe(passphrase.data(), passphrase.size());
      SOCKET peer = INVALID_SOCKET;
      if (role_ == Role::Host) {
      SOCKET listener = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
      if (listener == INVALID_SOCKET) throw std::runtime_error("Could not create LAN host socket.");
      {
        std::lock_guard<std::mutex> lock(socket_mutex_);
        listen_socket_ = uintptr_t(listener);
      }
      BOOL reuse = TRUE;
      setsockopt(listener, SOL_SOCKET, SO_REUSEADDR,
                 reinterpret_cast<const char*>(&reuse), sizeof(reuse));
      sockaddr_in endpoint{};
      endpoint.sin_family = AF_INET;
      endpoint.sin_addr.s_addr = htonl(INADDR_ANY);
      endpoint.sin_port = htons(port);
      if (bind(listener, reinterpret_cast<sockaddr*>(&endpoint), sizeof(endpoint)) == SOCKET_ERROR)
        throw std::runtime_error("Could not bind the LAN port. It may already be in use or blocked.");
      if (listen(listener, 1) == SOCKET_ERROR)
        throw std::runtime_error("Could not listen for the LAN opponent.");
      int endpoint_size = sizeof(endpoint);
      if (getsockname(listener, reinterpret_cast<sockaddr*>(&endpoint), &endpoint_size) == 0)
        bound_port_ = ntohs(endpoint.sin_port);
      SetState(State::Waiting);
      peer = accept(listener, nullptr, nullptr);
      if (peer == INVALID_SOCKET) {
        if (stopping_) throw std::runtime_error("Session closed while waiting for a player.");
        throw std::runtime_error("LAN player could not connect to the host.");
      }
      {
        std::lock_guard<std::mutex> lock(socket_mutex_);
        if (listen_socket_ == uintptr_t(listener)) listen_socket_ = invalid_socket_value;
        peer_socket_ = uintptr_t(peer);
      }
      closesocket(listener);
      const BOOL no_delay = TRUE;
      setsockopt(peer, IPPROTO_TCP, TCP_NODELAY,
                 reinterpret_cast<const char*>(&no_delay), sizeof(no_delay));
      } else {
      addrinfo hints{};
      hints.ai_family = AF_UNSPEC;
      hints.ai_socktype = SOCK_STREAM;
      hints.ai_protocol = IPPROTO_TCP;
      addrinfo* results = nullptr;
      const std::string service = std::to_string(port);
      const int lookup = getaddrinfo(address.c_str(), service.c_str(), &hints, &results);
      if (lookup != 0) throw std::runtime_error("Host address could not be resolved.");
      for (addrinfo* result = results; result && !stopping_; result = result->ai_next) {
        peer = socket(result->ai_family, result->ai_socktype, result->ai_protocol);
        if (peer == INVALID_SOCKET) continue;
        if (connect(peer, result->ai_addr, int(result->ai_addrlen)) == 0) break;
        closesocket(peer);
        peer = INVALID_SOCKET;
      }
      freeaddrinfo(results);
      if (peer == INVALID_SOCKET) {
        if (stopping_) throw std::runtime_error("Session closed while connecting.");
        throw std::runtime_error("Could not connect to host. Check its LAN address, port, and firewall.");
      }
      {
        std::lock_guard<std::mutex> lock(socket_mutex_);
        peer_socket_ = uintptr_t(peer);
      }
      const BOOL no_delay = TRUE;
      setsockopt(peer, IPPROTO_TCP, TCP_NODELAY,
                 reinterpret_cast<const char*>(&no_delay), sizeof(no_delay));
      }
    }

    std::vector<unsigned char> message;
    if (role_ == Role::Client) {
      if (!ReceiveFrame(message) || message.empty() || message[0] != message_bundle ||
          message.size() > max_package_bytes + 1)
        throw std::runtime_error("Host bundle transfer failed authentication or validation.");
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        remote_package_.assign(message.begin() + 1, message.end());
      }
      if (remote_package_.empty()) throw std::runtime_error("Host sent an empty bot bundle.");
      if (!SendFrame(Message(message_bundle, local_package)))
        throw std::runtime_error("Could not send the joining player's bot bundle.");
    } else {
      if (!SendFrame(Message(message_bundle, local_package)))
        throw std::runtime_error("Could not send the host bot bundle.");
      if (!ReceiveFrame(message) || message.empty() || message[0] != message_bundle ||
          message.size() > max_package_bytes + 1)
        throw std::runtime_error("Joining player bundle transfer failed authentication or validation.");
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        remote_package_.assign(message.begin() + 1, message.end());
      }
      if (remote_package_.empty()) throw std::runtime_error("Joining player sent an empty bot bundle.");
    }
    Wipe(message.data(), message.size());
    Wipe(local_package.data(), local_package.size());
    local_package.clear();
    SetState(State::PackageReady);

    {
      std::unique_lock<std::mutex> lock(state_mutex_);
      ready_cv_.wait(lock, [&] { return ready_requested_ || stopping_.load(); });
    }
    if (stopping_) throw std::runtime_error("Session closed before both models were ready.");
    if (!SendFrame(Message(message_ready)))
      throw std::runtime_error("Could not signal match model readiness.");
    if (!ReceiveFrame(message) || message.size() != 1 || message[0] != message_ready)
      throw std::runtime_error("Opponent did not confirm the same MuJoCo model is ready.");
    SetState(State::Connected);
    Wipe(message.data(), message.size());

    while (!stopping_) {
      if (!ReceiveFrame(message)) {
        if (!stopping_) throw std::runtime_error("LAN connection lost.");
        break;
      }
      if (message.empty()) throw std::runtime_error("Received an empty LAN message.");
      if (role_ == Role::Host && message[0] == message_input) {
        if (message.size() != 1 + 3 * sizeof(float))
          throw std::runtime_error("Received an invalid controller input packet.");
        float values[3]{};
        std::memcpy(values, message.data() + 1, sizeof(values));
        if (!std::isfinite(values[0]) || !std::isfinite(values[1]) ||
            !std::isfinite(values[2]))
          throw std::runtime_error("Received non-finite controller values.");
        std::lock_guard<std::mutex> lock(state_mutex_);
        remote_input_ = {std::clamp(values[0], -1.0f, 1.0f),
                         std::clamp(values[1], -1.0f, 1.0f),
                         std::clamp(values[2], 0.0f, 1.0f)};
        remote_input_time_ = std::chrono::steady_clock::now();
      } else if (role_ == Role::Client && message[0] == message_snapshot) {
        if (message.size() < 1 + sizeof(double) + 8)
          throw std::runtime_error("Received a truncated physics snapshot.");
        const double time = ReadDouble(message.data() + 1);
        const uint32_t nq = ReadU32(message.data() + 1 + sizeof(double));
        const uint32_t nv = ReadU32(message.data() + 1 + sizeof(double) + 4);
        const uint64_t expected = 1 + sizeof(double) + 8ull +
          (uint64_t(nq) + nv) * sizeof(double);
        if (!std::isfinite(time) || nq > 1000000 || nv > 1000000 ||
            expected != message.size())
          throw std::runtime_error("Received an invalid physics snapshot.");
        Snapshot next;
        next.time = time;
        next.qpos.resize(nq);
        next.qvel.resize(nv);
        size_t offset = 1 + sizeof(double) + 8;
        for (uint32_t i = 0; i < nq; ++i, offset += sizeof(double))
          next.qpos[i] = ReadDouble(message.data() + offset);
        for (uint32_t i = 0; i < nv; ++i, offset += sizeof(double))
          next.qvel[i] = ReadDouble(message.data() + offset);
        if (!std::all_of(next.qpos.begin(), next.qpos.end(),
                         [](double value) { return std::isfinite(value); }) ||
            !std::all_of(next.qvel.begin(), next.qvel.end(),
                         [](double value) { return std::isfinite(value); }))
          throw std::runtime_error("Received non-finite MuJoCo state.");
        std::lock_guard<std::mutex> lock(state_mutex_);
        snapshot_ = std::move(next);
        snapshot_available_ = true;
      } else {
        throw std::runtime_error("Received an unexpected LAN message for this peer role.");
      }
      Wipe(message.data(), message.size());
      message.clear();
    }
  } catch (const std::exception& exception) {
    if (!stopping_) {
      failure = exception.what();
      SetState(State::Failed, failure);
    }
  }
  Wipe(local_package.data(), local_package.size());
  Wipe(passphrase.data(), passphrase.size());
  CloseSockets();
  WSACleanup();
  if (GetState() != State::Failed) SetState(State::Stopped);
}
