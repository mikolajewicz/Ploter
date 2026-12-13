#pragma once

#ifdef _MSC_VER
#include <string.h>
#define strcasecmp _stricmp
#define strncasecmp _strnicmp
#endif

#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <deque>
#include <iostream>
#include <map>
#include <string>
#include <vector>
#include <cctype>
#include <utility>
#include <limits>
using byte = uint8_t;
using boolean = bool;
inline bool isAlpha(int c){return std::isalpha(c);}
inline bool isDigit(int c){return std::isdigit(c);}
inline bool isAlphaNumeric(int c){return std::isalnum(c);}
inline bool isSpace(int c){return std::isspace(c);}
inline bool isWhitespace(int c){return c==' ' || c=='\t';}
#define RTC_DATA_ATTR
constexpr int HIGH=1, LOW=0, OUTPUT=1, INPUT=0, SERIAL_8N1=0, HEX=16, BIN=2;
using std::min;
using std::max;
using std::abs;
using std::isfinite;
template<class T> T constrain(T v,T lo,T hi){return std::clamp(v,lo,hi);}
inline uint64_t czas_us=0;
inline uint32_t micros(){return uint32_t(czas_us);}
inline uint32_t millis(){return uint32_t(czas_us/1000);}
inline void delayMicroseconds(unsigned us){czas_us+=us;}
inline void delay(unsigned ms){czas_us+=uint64_t(ms)*1000;}
inline void pinMode(int,int){}
void digitalWrite(int,int);
int digitalRead(int);
class String:public std::string {
public:
 using std::string::string;
 String(const std::string& str):std::string(str){}
 void trim(){erase(0,find_first_not_of(" \r\n\t"));erase(find_last_not_of(" \r\n\t")+1);}
 void toUpperCase(){for(char& c:*this)c=std::toupper((unsigned char)c);}
 void toLowerCase(){for(char& c:*this)c=std::tolower((unsigned char)c);}
 bool startsWith(const char* x)const{return rfind(x,0)==0;}
 bool isEmpty()const{return empty();}
 int indexOf(char c)const{auto p=find(c);return p==npos?-1:int(p);}
 String substring(size_t a,size_t b=npos)const{return a>=size()?String():String(substr(a,b-a));}
 void remove(size_t a,size_t n=npos){if(a<size())erase(a,n);}
 void toCharArray(char* dst,size_t n)const{if(n)snprintf(dst,n,"%s",c_str());}
};
struct SerialPort {
 std::deque<unsigned char> in;
 template<typename... Args> void begin(Args...){}
 size_t available()const{return in.size();}
 int read(){if(in.empty())return -1;int a=in.front();in.pop_front();return a;}
 void println(){std::cout<<'\n';}
 template<class T> void print(const T& x){std::cout<<x;}
 void print(unsigned char x){std::cout<<unsigned(x);}
 template<class T> void println(const T& x){print(x);println();}
 template<class T> void println(T x,int base){if(base==HEX)std::cout<<std::hex<<x<<std::dec;else print(x);println();}
 template<class... A> void printf(const char* fmt,A... a){std::printf(fmt,a...);}
};
inline SerialPort Serial,Serial1,Serial2;
