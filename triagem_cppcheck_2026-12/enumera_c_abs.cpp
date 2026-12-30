#include <climits>
#include <cstdint>
#include <cstdio>
#define MASK(n) (n >> (sizeof(n) * CHAR_BIT - 1))
constexpr unsigned c_abs(int n){ return (n + MASK(n)) ^ MASK(n); }
int main(){ unsigned mx=0; for(int d=-128; d<=127; d++){ unsigned a=c_abs((int8_t)d); if(a>mx) mx=a; } printf("max c_abs=%u (tabela tem 129 entradas, indices 0..128)\n",mx); }
