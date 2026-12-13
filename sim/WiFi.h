#pragma once
// Wejście programu używa ścieżki USB. TCP oraz OTA są wyłączone.
struct WiFiClient {
 void stop(){} bool connected(){return false;} operator bool()const{return false;}
 void setNoDelay(bool){} void setTimeout(int){} void println(const char*){}
 int available(){return 0;} int read(){return -1;} size_t write(const uint8_t*,size_t){return 0;}
};
struct WiFiServer{WiFiServer(int){} void begin(){} void end(){} WiFiClient available(){return {};}};
constexpr int WL_CONNECTED=1;
inline struct Network{int status(){return 0;}} WiFi;
