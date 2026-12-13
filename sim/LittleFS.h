#pragma once
#include "Arduino.h"
#include <memory>
struct File{
 std::shared_ptr<std::string> content;
 size_t pos=0;
 operator bool()const{return !!content;}
 size_t write(uint8_t c){content->push_back(char(c));return 1;}
 bool available()const{return content && pos<content->size();}
 String readStringUntil(char c){
  auto end=content->find(c,pos);String s=content->substr(pos,end-pos);
  pos=end==std::string::npos?content->size():end+1;return s;
 }
 void close(){content.reset();}
};
inline struct FS{
 std::map<std::string,std::shared_ptr<std::string>> files;
 bool begin(bool){return true;}
 void remove(std::string p){files.erase(p);}
 bool exists(std::string p){return files.count(p);}
 bool rename(std::string p,std::string d){if(!exists(p))return false;files[d]=files[p];remove(p);return true;}
 File open(std::string p,const char* m){
  if(*m=='w')files[p]=std::make_shared<std::string>();
  if(!exists(p))return {};
  return {files.at(p)};
 }
} LittleFS;
