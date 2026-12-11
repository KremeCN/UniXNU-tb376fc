// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "ImageLoader.h"

_Static_assert(sizeof(MD_SEC_CONTEXT_V2) == 480, "SEC assembly context extent");
_Static_assert(offsetof(MD_SEC_CONTEXT_V2, Legacy.StackBase) == 32, "SEC stack ABI");
_Static_assert(offsetof(MD_SEC_CONTEXT_V2, Magic) == 72, "SEC V2 prefix ABI");

#define MAX_SECTIONS 32u
#define MAX_IMAGE (64u * 1024u * 1024u)
static uint16_t u16(const unsigned char *p) { return (uint16_t)(p[0] | p[1]<<8); }
static uint32_t u32(const unsigned char *p) { return (uint32_t)u16(p) | (uint32_t)u16(p+2)<<16; }
static uint64_t u64(const unsigned char *p) { return u32(p) | (uint64_t)u32(p+4)<<32; }
static void put64(unsigned char *p, uint64_t v) { unsigned i; for(i=0;i<8;i++) p[i]=(unsigned char)(v>>(8*i)); }
static int bound(uint64_t off, uint64_t len, uint64_t size) { return off<=size && len<=size-off; }
typedef struct { uint32_t va, size, raw, bytes, flags; } SECTION;
static int mapped(SECTION *s, unsigned n, uint64_t rva, uint64_t bytes, int executable)
{
  unsigned i;
  for(i=0;i<n;i++) if (rva>=s[i].va && bound(rva-s[i].va,bytes,s[i].size) &&
      (!executable || ((s[i].flags & 0x20000000u) &&
                      bound(rva-s[i].va,bytes,s[i].bytes)))) return 1;
  return 0;
}
static unsigned char source_byte(const unsigned char *p, SECTION *s, unsigned n, uint64_t rva)
{
  unsigned i;
  for(i=0;i<n;i++) if(rva>=s[i].va && rva-s[i].va<s[i].size)
    return rva-s[i].va<s[i].bytes ? p[s[i].raw+rva-s[i].va] : 0;
  return 0;
}
static uint64_t source64(const unsigned char *p, SECTION *s, unsigned n, uint64_t rva)
{
  unsigned i; uint64_t v=0;
  for(i=0;i<8;i++) v|=(uint64_t)source_byte(p,s,n,rva+i)<<(8*i);
  return v;
}
int il_load(void *buffer, uint64_t backing, const IL_REQUEST *input, IL_RESULT *result)
{
  IL_REQUEST r; MD_LAYOUT layout; SECTION s[MAX_SECTIONS];
  unsigned char *image=buffer, *dst; const unsigned char *p, *o, *h;
  uint64_t base=(uintptr_t)buffer, preferred, target, pos, end, last=0;
  uint32_t pe, headers, size, entry, reloc, relocsize, count, block, page, rr, sa, fa;
  unsigned n,i,j; IL_RESULT success;
  if(!buffer || !input || !result) return 0;
  r=*input;
  if(r.Context.Legacy.ImageBase!=base || r.Context.Legacy.ImageSize!=backing ||
     backing>UINT64_MAX-base || !bound(r.FileOffset,r.FileSize,backing) ||
     !bound(r.SecOffset,r.SecCapacity,backing) ||
     !bound(r.ContextOffset,sizeof(r.Context),backing) || r.FileSize<64) return 0;
  p=image+r.FileOffset;
  if(u16(p)!=0x5a4d) return 0;
  pe=u32(p+60);
  if(!bound(pe,24,r.FileSize) || u32(p+pe)!=0x4550 || u16(p+pe+4)!=0xaa64 ||
     (u16(p+pe+22)&1)) return 0;
  n=u16(p+pe+6); count=u16(p+pe+20);
  if(!n || n>MAX_SECTIONS || count<240 || !bound((uint64_t)pe+24,(uint64_t)count+n*40,r.FileSize)) return 0;
  o=p+(uint64_t)pe+24;
  sa=u32(o+32); fa=u32(o+36);
  if(u16(o)!=0x20b || u32(o+108)!=16 || sa<2048 || sa>65536 ||
     (sa&(sa-1)) || fa<512 || fa>65536 || (fa&(fa-1)) || fa>sa ||
     (sa<4096 && sa!=fa)) return 0;
  /* Debug records are inert bounded metadata; no imports, TLS or certificates. */
  for(i=0;i<16;i++) if(i!=5 && i!=6 && (u32(o+112+i*8) || u32(o+116+i*8))) return 0;
  entry=u32(o+16); preferred=u64(o+24); size=u32(o+56); headers=u32(o+60);
  reloc=u32(o+152); relocsize=u32(o+156);
  if(!size || size>MAX_IMAGE || (size&(sa-1)) || size>r.SecCapacity ||
     !headers || (headers&(fa-1)) || headers>size || headers>r.FileSize ||
     (uint64_t)pe+24+count+n*40>headers || (preferred&(sa-1)) || preferred>UINT64_MAX-size) return 0;
  target=base+r.SecOffset;
  if((target&(sa-1)) || (entry&3) || (r.VectorRva&2047)) return 0;
  for(i=0;i<n;i++) {
    h=o+count+i*40;
    s[i]=(SECTION){u32(h+12),u32(h+8),u32(h+20),u32(h+16),u32(h+36)};
    if(!s[i].size || (s[i].va&(sa-1)) || s[i].va<headers ||
       !bound(s[i].va,s[i].size,size) || s[i].bytes>s[i].size ||
       (s[i].bytes && ((s[i].raw&(fa-1)) || (s[i].bytes&(fa-1)) || s[i].raw<headers ||
        !bound(s[i].raw,s[i].bytes,r.FileSize))) ||
       ((s[i].flags&0x20000000u) && (s[i].flags&0x80000000u))) return 0;
    for(j=0;j<i;j++) {
      if(s[i].va<(uint64_t)s[j].va+s[j].size && s[j].va<(uint64_t)s[i].va+s[i].size) return 0;
      if(s[i].bytes && s[j].bytes && s[i].raw<(uint64_t)s[j].raw+s[j].bytes && s[j].raw<(uint64_t)s[i].raw+s[i].bytes) return 0;
    }
  }
  if(!mapped(s,n,entry,4,1) || !mapped(s,n,r.VectorRva,2048,1) ||
     !relocsize || !mapped(s,n,reloc,relocsize,0)) return 0;
  if (u32(o+164)) {
    if (u32(o+164)%28 || !mapped(s,n,u32(o+160),u32(o+164),0)) return 0;
  } else if (u32(o+160)) return 0;
  /* Strict monotonically ordered DIR64 targets reject duplicates without scratch allocation. */
  pos=reloc; end=pos+relocsize;
  while(pos<end) {
    if(end-pos<8) return 0;
    page=(uint32_t)source64(p,s,n,pos); block=(uint32_t)(source64(p,s,n,pos)>>32);
    if((page&4095) || block<8 || (block&3) || block>end-pos) return 0;
    for(i=8;i<block;i+=2) {
      rr=source_byte(p,s,n,pos+i) | (uint32_t)source_byte(p,s,n,pos+i+1)<<8;
      if(!rr) continue;
      if((rr>>12)!=10) return 0;
      uint64_t fix=(uint64_t)page+(rr&4095), value;
      if((fix&7) || !mapped(s,n,fix,8,0) || fix<last ||
         (fix<end && reloc<fix+8)) return 0;
      last=fix+8; value=source64(p,s,n,fix);
      if(value<preferred || value-preferred>=size) return 0;
    }
    pos+=block;
  }
  if(r.Context.Sec.base!=target || r.Context.Sec.size!=size ||
     r.Context.PeFile.base!=base+r.FileOffset || r.Context.PeFile.size!=r.FileSize ||
     !md_sec_layout_v2(&r.Context,base+r.ContextOffset,target+entry,
                       target+r.VectorRva,56,&layout)) return 0;
  /* All failure paths precede the first store to the Image. */
  dst=image+r.SecOffset;
  for(pos=0;pos<size;pos++) dst[pos]=0;
  for(pos=0;pos<headers;pos++) dst[pos]=p[pos];
  for(i=0;i<n;i++) for(pos=0;pos<s[i].bytes;pos++) dst[s[i].va+pos]=p[s[i].raw+pos];
  pos=reloc;
  while(pos<end) {
    page=u32(dst+pos); block=u32(dst+pos+4);
    for(i=8;i<block;i+=2) {
      rr=u16(dst+pos+i); if(!rr) continue;
      uint64_t fix=(uint64_t)page+(rr&4095);
      put64(dst+fix,target+(u64(dst+fix)-preferred));
    }
    pos+=block;
  }
  for(pos=0;pos<sizeof(r.Context);pos++) image[r.ContextOffset+pos]=((const unsigned char *)&r.Context)[pos];
  success=(IL_RESULT){target+entry,target+r.VectorRva,base+r.ContextOffset};
  *result=success;
  return 1;
}
