#pragma once
#include <cstddef>
#include <cstring>
#include <string>
#define SERIAL_8N1 0
inline std::string uartCommands;
inline int uartBegins = 0, uartEnds = 0;
inline bool uartFail = false;
inline std::string uartReply = "SET MODE 1\r\n";
inline std::string uartMode2Reply = "SET MODE 2\r\n";
inline std::string uartVersionReply = "AT+GVER=V1.2.3\r\n";
inline std::string uartScanReply = "INQUIRING START\r\nAT+BT:001122334455Test Headphones\r\nINQ COMPLETE\r\n";
inline std::string uartConnectReply = "CONNECT SUCCESS\r\n";
inline std::string uartActiveReply;
inline size_t uartReplyPos = 0;
inline int uartMissedReplies = 0;
inline bool uartReplyActive = false;
inline size_t uartRxBufferSize = 256;
inline size_t uartFragmentEvery = 0;
inline size_t uartLastPause = size_t(-1);
class HardwareSerial {
 public:
  explicit HardwareSerial(int n) { if (n != (FREEINK_DEVICE_METALIO_EINK4_PLUS ? 1 : 2)) __builtin_abort(); }
  size_t setRxBufferSize(size_t size) { uartRxBufferSize = size; return size; }
  void begin(int baud, int, int rx, int tx) {
    if (baud != 115200 || rx != (FREEINK_DEVICE_METALIO_EINK4_PLUS ? 38 : 47) ||
        tx != (FREEINK_DEVICE_METALIO_EINK4_PLUS ? 39 : 48)) __builtin_abort();
    ++uartBegins;
    uartReplyActive = false;
  }
  size_t print(const char* text) {
    uartCommands += text;
    if (strstr(text, "AT+MODE=1")) {
      uartActiveReply = uartReply;
      uartReplyPos = 0;
      uartReplyActive = uartMissedReplies == 0;
      if (uartMissedReplies > 0) --uartMissedReplies;
    } else if (strstr(text, "AT+MODE=2")) {
      uartActiveReply = uartMode2Reply; uartReplyPos = 0; uartReplyActive = true;
    } else if (strstr(text, "AT+GVER=")) {
      uartActiveReply = uartVersionReply; uartReplyPos = 0; uartReplyActive = true;
    } else if (strstr(text, "AT+INQUIRING")) {
      uartActiveReply = uartScanReply; uartReplyPos = 0; uartReplyActive = true;
    } else if (strstr(text, "AT+CONNECT=")) {
      uartActiveReply = uartConnectReply; uartReplyPos = 0; uartReplyActive = true;
    }
    return uartFail ? 0 : strlen(text);
  }
  int available() {
    if (!uartReplyActive || uartReplyPos >= uartActiveReply.size()) return 0;
    if (uartFragmentEvery && uartReplyPos && uartReplyPos % uartFragmentEvery == 0 && uartLastPause != uartReplyPos) {
      uartLastPause = uartReplyPos; return 0;
    }
    return static_cast<int>(uartActiveReply.size() - uartReplyPos);
  }
  int read() { return uartReplyActive && uartReplyPos < uartActiveReply.size() ? static_cast<unsigned char>(uartActiveReply[uartReplyPos++]) : -1; }
  void flush() {}
  void end() { ++uartEnds; uartReplyActive = false; }
};
