// Only the names and PLT shape model Transport. These are toy signatures.
#define Z(i, name) extern unsigned name(unsigned); __asm__(".type " #name ", @function");
#include "symbols.def"
#undef Z

unsigned dispatch(unsigned slot, unsigned x) {
    switch (slot) {
#define Z(i, name) case i: return name(x);
#include "symbols.def"
#undef Z
    default: return 0;
    }
}
