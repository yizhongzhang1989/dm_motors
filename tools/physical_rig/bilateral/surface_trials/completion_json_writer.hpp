#pragma once
#include <array>
#include <rosidl_runtime_cpp/bounded_vector.hpp>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <optional>
#include <ostream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>
namespace witness_json {
inline void write(std::ostream& s,const std::string& v) {
 s.put('"');constexpr char hex[]="0123456789abcdef";
 for(unsigned char c:v){
  if(c=='"'||c=='\\'){s.put('\\');s.put(c);}
  else if(c<32){s<<"\\u00";s.put(hex[c>>4]);s.put(hex[c&15]);}
  else s.put(c);
 }
 s.put('"');
}
inline void write(std::ostream& s,const char* v){write(s,std::string(v));}
template<class T,std::enable_if_t<std::is_arithmetic_v<T>,int> =0>
void write(std::ostream& s,T v){
 if constexpr(std::is_same_v<T,bool>)s<<(v?"true":"false");
 else if constexpr(std::is_floating_point_v<T>){
  if(!std::isfinite(v))throw std::runtime_error("nonfinite JSON value");
  s<<std::showpoint<<std::setprecision(std::numeric_limits<double>::max_digits10)<<static_cast<double>(v)<<std::noshowpoint;
 }else if constexpr(std::is_signed_v<T>)s<<static_cast<int64_t>(v);
 else s<<static_cast<uint64_t>(v);
}
template<class T>void write(std::ostream& s,const std::optional<T>& v){if(v)write(s,*v);else s<<"null";}
template<class T,size_t N>void write(std::ostream& s,const std::array<T,N>& v){
 s<<'[';bool comma=false;for(const auto& x:v){if(comma)s<<',';comma=true;write(s,x);}s<<']';
}
template<class T,class A>void write(std::ostream& s,const std::vector<T,A>& v){
 s<<'[';bool comma=false;for(const auto& x:v){if(comma)s<<',';comma=true;write(s,x);}s<<']';
}
template<class T,size_t N,class A>void write(std::ostream& s,const rosidl_runtime_cpp::BoundedVector<T,N,A>& v){
 s<<'[';bool comma=false;for(const auto& x:v){if(comma)s<<',';comma=true;write(s,x);}s<<']';
}
// Generated overloads appear before Object so its member lookup includes them.
}
