/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 NativeAdreno contributors
 * Copyright (c) 2026 KremeCN and UniXNU-tb376fc Contributors
 */
#include "NativeAdrenoPool.h"
#include <IOKit/IOLib.h>
extern "C" boolean_t PE_parse_boot_argn(const char *,void *,int);
extern "C" uint64_t gPhysBase,gPhysSize;   /* the kernel's own DRAM: what phystokv covers and the VM manages */
extern "C" {volatile uint32_t native_adreno_pool_state[12]={0,0,0,0,0,0,0,0,0,0,~0u,0},native_adreno_pool_fallbacks[8];
    volatile uint64_t native_adreno_pool_zero[4];volatile uint32_t native_adreno_pool_views[5];
    volatile uint64_t native_adreno_pool_zero_skip[2];
    volatile uint64_t native_adreno_pool_bg_zero[2];}
namespace {
/* One registered range:
 *   `used`:     bit=1 while owned by a live grant OR temporarily claimed by the background scrubber.
 *   `viewed`:   bit=1 when a client could have mapped the page since its last cache-line drop (dc civac).
 *   `clean`:    bit=1 ONLY when the page is free and guaranteed 100% zero-initialized (0x00) + cache-clean in DRAM!
 *   `recycled`: bit=1 when the page was freed back via NativeAdrenoPoolRelease and awaits urgent background zero-fill. */
struct Range {
    Range *next;
    uint64_t physical;
    size_t pages,free_pages;
    uint64_t *used,*viewed,*clean,*recycled;
    unsigned char *mapping;
    void *mapping_owner;
};
Range *ranges;
IOLock *poolGate,*registration;
uint64_t freePages,lowestFree,alivePages,retiredPages,cleanPages,recycledDirtyPages;
void (*dirtyNotifier)(void);

/* Pure-GPR SWAR popcount (0 FP/SIMD, 0 libgcc __popcountdi2 helper). */
static inline uint64_t popcnt64Gpr(uint64_t x)
{
    x = x - ((x >> 1) & UINT64_C(0x5555555555555555));
    x = (x & UINT64_C(0x3333333333333333)) + ((x >> 2) & UINT64_C(0x3333333333333333));
    x = (x + (x >> 4)) & UINT64_C(0x0f0f0f0f0f0f0f0f);
    return (x * UINT64_C(0x0101010101010101)) >> 56;
}
static inline uint64_t countBits(const uint64_t *bits,size_t from,size_t count)
{
    uint64_t total=0;
    for(size_t at=from,end=from+count;at<end;) {
        const size_t bit=at%64,span=end-at<64-bit?end-at:64-bit;
        const uint64_t mask=(span==64?~UINT64_C(0):(UINT64_C(1)<<span)-1)<<bit;
        total+=popcnt64Gpr(bits[at/64]&mask);
        at+=span;
    }
    return total;
}
/* A lock made on first use: the board may register before anything else of the driver ran. */
IOLock *lockOnce(IOLock **slot)
{
    if(IOLock *made=__atomic_load_n(slot,__ATOMIC_ACQUIRE))return made;
    IOLock *fresh=IOLockAlloc();
    if(!fresh)return nullptr;
    IOLock *expected=nullptr;
    if(__atomic_compare_exchange_n(slot,&expected,fresh,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE))return fresh;
    IOLockFree(fresh);
    return expected;
}
uint32_t kib(uint64_t pages) {return pages>(UINT32_MAX>>2)?UINT32_MAX:(uint32_t)(pages<<2);}
void noteFallback(unsigned why) {__atomic_fetch_add(&native_adreno_pool_fallbacks[why&7],1,__ATOMIC_RELAXED);}
/* The first bit equal to value in [from, end); end when there is none. */
size_t scan(const uint64_t *bits,size_t from,size_t end,bool value)
{
    while(from<end) {
        uint64_t word=value?bits[from/64]:~bits[from/64];
        word&=~UINT64_C(0)<<(from%64);
        if(word) {
            const size_t at=(from&~(size_t)63)+(size_t)__builtin_ctzll(word);
            return at<end?at:end;
        }
        from=(from&~(size_t)63)+64;
    }
    return end;
}
/* The last bit equal to false in [from, end); assumes at least one false bit exists in [from, end). */
size_t scanLastZero(const uint64_t *bits,size_t from,size_t end)
{
    size_t idx=end;
    while(idx>from) {
        const size_t w=(idx-1)/64;
        const size_t lo=(from>w*64)?(from-w*64):0;
        const size_t hi=idx-w*64; /* 1..64 */
        uint64_t mask=(hi==64)?~UINT64_C(0):((UINT64_C(1)<<hi)-1);
        mask&=~UINT64_C(0)<<lo;
        const uint64_t zeros=(~bits[w])&mask;
        if(zeros)return w*64+(size_t)(63-__builtin_clzll(zeros));
        idx=w*64;
    }
    return from;
}
void fill(uint64_t *bits,size_t from,size_t count,bool value)
{
    for(size_t at=from,end=from+count;at<end;) {
        const size_t bit=at%64,span=end-at<64-bit?end-at:64-bit;
        const uint64_t mask=(span==64?~UINT64_C(0):(UINT64_C(1)<<span)-1)<<bit;
        if(value)bits[at/64]|=mask;else bits[at/64]&=~mask;
        at+=span;
    }
}
/* The next run of free pages of the range at or after from. */
bool nextFree(const Range &range,size_t from,size_t *start,size_t *length)
{
    const size_t first=scan(range.used,from,range.pages,false);
    if(first>=range.pages)return false;
    *start=first;*length=scan(range.used,first,range.pages,true)-first;
    return true;
}
bool below(const Range &range,uint64_t limit) {return range.physical+(uint64_t)range.pages*4096<=limit;}
void noteFree(bool updateLowest=true)
{
    if(updateLowest && freePages<lowestFree)lowestFree=freePages;
    native_adreno_pool_state[2]=kib(freePages);native_adreno_pool_state[3]=kib(lowestFree);
}
/* Find a contiguous sub-span of `need` already-clean (100% zeroed) pages in [start, start+length), preferring run edges. */
bool findCleanSubrun(const Range &range,size_t start,size_t length,size_t need,size_t *outSub,bool *outEdge)
{
    if(!range.clean || length<need)return false;
    const size_t end=start+length;
    /* Check tail and head edges first at 64-pages/step so free runs shave cleanly without splitting! */
    if(scan(range.clean,end-need,end,false)>=end) {*outSub=end-need;*outEdge=true;return true;}
    if(length>need && scan(range.clean,start,start+need,false)>=start+need) {*outSub=start;*outEdge=true;return true;}
    for(size_t p=start;p<end;) {
        const size_t cStart=scan(range.clean,p,end,true);
        if(cStart>=end)break;
        const size_t cEnd=scan(range.clean,cStart,end,false);
        if(cEnd-cStart>=need) {
            *outSub=cStart;
            *outEdge=(cStart==start || cStart+need==end);
            return true;
        }
        p=cEnd;
    }
    return false;
}
/* count pages of the range from start become the grant's next run. Under the gate.
 * ZERO-GHOSTING INVARIANT: scrub_pages is 0 IF AND ONLY IF every single page in [start, start+count)
 * has range.clean[p]==1 (proven zeroed and cache-clean). Every dirty page is included in [scrubOff, scrubOff+scrubCnt)! */
void take(Range &range,size_t start,size_t count,NativeAdrenoPoolGrant *grant)
{
    fill(range.used,start,count,true);
    const uint64_t wasClean=countBits(range.clean,start,count);
    const uint64_t wasRec=countBits(range.recycled,start,count);
    cleanPages=(cleanPages>=wasClean)?(cleanPages-wasClean):0;
    recycledDirtyPages=(recycledDirtyPages>=wasRec)?(recycledDirtyPages-wasRec):0;
    uint32_t scrubOff=0,scrubCnt=0;
    bool viewed=false;
    const size_t end=start+count;
    const size_t firstDirty=scan(range.clean,start,end,false);
    if(firstDirty<end) {
        const size_t lastDirty=scanLastZero(range.clean,firstDirty,end);
        scrubOff=(uint32_t)(firstDirty-start);
        scrubCnt=(uint32_t)(lastDirty-firstDirty+1);
        viewed=scan(range.viewed,firstDirty,lastDirty+1,true)<lastDirty+1;
    }
    fill(range.clean,start,count,false);
    fill(range.recycled,start,count,false);
    fill(range.viewed,start,count,false);
    range.free_pages-=count;freePages-=count;
    grant->runs[grant->count++]={range.physical+(uint64_t)start*4096,(uint64_t)count*4096,range.mapping+start*4096,
                                 viewed?UINT64_C(1):0,scrubOff,scrubCnt};
}
Range *rangeOf(uint64_t physical)
{
    for(Range *range=ranges;range;range=range->next)
        if(physical>=range->physical && physical-range->physical<(uint64_t)range->pages*4096)return range;
    return nullptr;
}
/* The grant's runs go back to their ranges; `viewed` marks them for the cache pass of their next zero fill.
 * Returned pages are ALWAYS marked clean=0 (dirty) and (when markRecycled=true) recycled=1 for urgent bg scrub. Under the gate. */
void giveBack(NativeAdrenoPoolGrant *grant,bool viewed,bool markRecycled)
{
    for(uint32_t i=0;i<grant->count;++i) {
        const NativeAdrenoPoolRun &run=grant->runs[i];
        Range *range=rangeOf(run.physical);
        if(!range)continue;   /* a run always lies in the range it was taken from */
        const size_t start=(size_t)((run.physical-range->physical)/4096),count=(size_t)(run.bytes/4096);
        fill(range->used,start,count,false);
        fill(range->clean,start,count,false);
        if(viewed || run.viewed)fill(range->viewed,start,count,true);
        if(markRecycled) {
            const uint64_t already=countBits(range->recycled,start,count);
            fill(range->recycled,start,count,true);
            recycledDirtyPages+=(count-already);
        }
        range->free_pages+=count;freePages+=count;
    }
    grant->count=0;
}
enum : unsigned {Served=100,NeedsRuns=101};
/* The pages of a grant, under the gate: prefers a 100% pre-zeroed (`clean==1`) contiguous run first
 * (< 2 us, 0 render-thread scrub!), else shortest single fitting run, else longest runs first. */
unsigned gather(size_t pages,uint64_t limit,NativeAdrenoPoolGrant *grant)
{
    uint64_t total=0,spare=0;
    for(const Range *range=ranges;range;range=range->next)if(below(*range,limit)) {total+=range->pages;spare+=range->free_pages;}
    if(!ranges)return NativeAdrenoPoolNoRange;
    if(!total)return NativeAdrenoPoolLimit;
    if(pages>total)return NativeAdrenoPoolTooLarge;
    if(pages>spare)return NativeAdrenoPoolExhausted;
    if(cleanPages>=pages) {
        Range *cleanRange=nullptr;
        size_t cleanSub=0,cleanEncl=SIZE_MAX;
        bool cleanEdge=false;
        for(Range *range=ranges;range;range=range->next) {
            if(!below(*range,limit) || range->free_pages<pages)continue;
            for(size_t from=0,start=0,length=0;nextFree(*range,from,&start,&length);from=start+length) {
                size_t sub=0;bool edge=false;
                if(length>=pages && findCleanSubrun(*range,start,length,pages,&sub,&edge)) {
                    if(!cleanRange || (edge && !cleanEdge) || (edge==cleanEdge && length<cleanEncl)) {
                        cleanRange=range;cleanSub=sub;cleanEncl=length;cleanEdge=edge;
                        if(edge && length==pages)break;
                    }
                }
            }
            if(cleanRange && cleanEdge && cleanEncl==pages)break;
        }
        if(cleanRange) {take(*cleanRange,cleanSub,pages,grant);noteFree();return Served;}
    }
    Range *best=nullptr;
    size_t bestStart=0,bestLength=SIZE_MAX,longest=0;
    for(Range *range=ranges;range && bestLength!=pages;range=range->next) {
        if(!below(*range,limit) || !range->free_pages)continue;
        for(size_t from=0,start=0,length=0;nextFree(*range,from,&start,&length);from=start+length) {
            if(length>longest)longest=length;
            if(length>=pages && length<bestLength) {best=range;bestStart=start;bestLength=length;if(length==pages)break;}
        }
    }
    if(best) {take(*best,bestStart,pages,grant);noteFree();return Served;}
    const size_t most=NativeAdrenoPoolRunLimit(pages);
    if(grant->capacity<most)return NeedsRuns;
    size_t remaining=pages;
    for(size_t floor=longest>1?longest/2:1;;floor=floor>1?floor/2:1) {
        for(Range *range=ranges;range && remaining;range=range->next) {
            if(!below(*range,limit) || !range->free_pages)continue;
            for(size_t from=0,start=0,length=0;remaining && nextFree(*range,from,&start,&length);from=start+length) {
                if(length<floor)continue;
                if(grant->count==most) {giveBack(grant,true,false);return NativeAdrenoPoolFragmented;}
                take(*range,start,length<remaining?length:remaining,grant);
                remaining-=length<remaining?length:remaining;
            }
        }
        if(!remaining) {noteFree();return Served;}
        if(floor==1) {giveBack(grant,true,false);return NativeAdrenoPoolExhausted;}   /* the free count said otherwise */
    }
}
size_t grantBytes(size_t capacity) {return sizeof(NativeAdrenoPoolGrant)+(capacity-1)*sizeof(NativeAdrenoPoolRun);}
NativeAdrenoPoolGrant *newGrant(size_t capacity)
{
    if(!capacity || capacity>UINT32_MAX)return nullptr;
    auto *grant=static_cast<NativeAdrenoPoolGrant *>(IOMallocZero(grantBytes(capacity)));
    if(grant)grant->capacity=(uint32_t)capacity;
    return grant;
}
bool wanted()
{
    if(native_adreno_pool_state[10]==~0u) {
        uint32_t on=1;PE_parse_boot_argn("gpu-pool",&on,sizeof on);
        native_adreno_pool_state[10]=on>2?1:on;
    }
    return native_adreno_pool_state[10]!=0;
}
/* Whether the pages of a grant a client could map go back to the pool (gpu-pool=2). */
bool recyclesViewed() {return wanted() && native_adreno_pool_state[10]==2;}
/* Find a contiguous run of free dirty pages (used==0 && clean==0); if onlyRecycled, also requires recycled==1. */
bool findDirtyRun(Range &range,bool onlyRecycled,size_t maxPages,size_t *outStart,size_t *outCount)
{
    const size_t words=(range.pages+63)/64;
    for(size_t w=0;w<words;++w) {
        uint64_t cand=(~range.used[w])&(~range.clean[w]);
        if(onlyRecycled)cand&=range.recycled[w];
        if(!cand)continue;
        const size_t start=w*64+(size_t)__builtin_ctzll(cand);
        if(start>=range.pages)return false;
        size_t end=start+1;
        const size_t limit=(range.pages-start<maxPages)?range.pages:(start+maxPages);
        while(end<limit) {
            const size_t ww=end/64,bb=end%64;
            uint64_t m=(~range.used[ww])&(~range.clean[ww]);
            if(onlyRecycled)m&=range.recycled[ww];
            const uint64_t bad=(~m)&(~UINT64_C(0)<<bb);
            if(bad) {
                const size_t stop=ww*64+(size_t)__builtin_ctzll(bad);
                end=(stop<limit)?stop:limit;
                break;
            }
            const size_t nextW=(ww+1)*64;
            end=(nextW<limit)?nextW:limit;
        }
        *outStart=start;
        *outCount=end-start;
        return *outCount>0;
    }
    return false;
}
}
extern "C" IOReturn native_adreno_pool_add(uint64_t physical,uint64_t bytes)
{
    IOReturn status=kIOReturnSuccess;
    if(!physical || !bytes || ((physical|bytes)&4095) || physical>UINT64_MAX-bytes || bytes/4096>SIZE_MAX/2)status=kIOReturnBadArgument;
    /* Memory the VM manages is never the pool's: the VM would hand the same page to someone else. */
    else if(!gPhysSize || !(physical+bytes<=gPhysBase || (physical>=gPhysBase && physical-gPhysBase>=gPhysSize)))status=kIOReturnNotPermitted;
    IOLock *const adding=status?nullptr:lockOnce(&registration),*const lock=status?nullptr:lockOnce(&poolGate);
    if(!status && (!adding || !lock))status=kIOReturnNoMemory;
    if(status) {__atomic_fetch_add(&native_adreno_pool_state[11],1,__ATOMIC_RELAXED);return status;}
    IOLockLock(adding);
    IOLockLock(lock);
    for(const Range *range=ranges;range;range=range->next)
        if(physical<range->physical+(uint64_t)range->pages*4096 && range->physical<physical+bytes)status=kIOReturnBusy;
    IOLockUnlock(lock);
    const size_t pages=(size_t)(bytes/4096),words=(pages+63)/64;
    Range *range=nullptr;
    if(!status) {
        range=static_cast<Range *>(IOMallocZero(sizeof(Range)));
        if(range) {
            range->physical=physical;range->pages=range->free_pages=pages;
            range->used=static_cast<uint64_t *>(IOMallocZero(words*8));
            range->viewed=static_cast<uint64_t *>(IOMallocZero(words*8));
            range->clean=static_cast<uint64_t *>(IOMallocZero(words*8));
            range->recycled=static_cast<uint64_t *>(IOMallocZero(words*8));
            if(range->used && range->viewed && range->clean && range->recycled)
                range->mapping=static_cast<unsigned char *>(NativeAdrenoPoolMapRange(physical,(size_t)bytes,&range->mapping_owner));
        }
        if(!range || !range->mapping) {
            if(range && range->used)IOFree(range->used,words*8);
            if(range && range->viewed)IOFree(range->viewed,words*8);
            if(range && range->clean)IOFree(range->clean,words*8);
            if(range && range->recycled)IOFree(range->recycled,words*8);
            if(range)IOFree(range,sizeof(Range));
            status=kIOReturnNoMemory;
        }
    }
    if(!status) {
        IOLockLock(lock);
        Range **tail=&ranges;while(*tail)tail=&(*tail)->next;
        if(!ranges)lowestFree=UINT64_MAX;
        /* Published whole: NativeAdrenoPoolContains walks the list without the gate. */
        __atomic_store_n(tail,range,__ATOMIC_RELEASE);
        freePages+=pages;
        native_adreno_pool_state[1]=native_adreno_pool_state[1]+kib(pages);
        noteFree();
        /* Last: an allocation that reads the count without the gate finds the range in place. */
        __atomic_fetch_add(&native_adreno_pool_state[0],1,__ATOMIC_RELEASE);
        IOLockUnlock(lock);
    } else __atomic_fetch_add(&native_adreno_pool_state[11],1,__ATOMIC_RELAXED);
    IOLockUnlock(adding);
    return status;
}
bool NativeAdrenoPoolUsable() {return __atomic_load_n(&native_adreno_pool_state[0],__ATOMIC_ACQUIRE) && wanted();}
IOReturn NativeAdrenoPoolAllocateForOwner(size_t bytes,uint64_t limit,bool write_combined,uint32_t owner_pid,bool allow_zero_skip,
                                          bool record_fallback,NativeAdrenoPoolGrant **out)
{
    (void)allow_zero_skip; /* ZERO-GHOSTING: dirty zero-skip is permanently disabled; only pre-zeroed clean pages skip sync scrub! */
    if(!out)return kIOReturnBadArgument;
    *out=nullptr;
    if(!bytes || (bytes&4095))return kIOReturnBadArgument;
    if(!NativeAdrenoPoolUsable()) {if(record_fallback)noteFallback(NativeAdrenoPoolNoRange);return kIOReturnUnsupported;}
    /* A BO with the default attribute is cleaned through the kernel's cacheable physical aperture, which has no pool page. */
    if(!write_combined) {if(record_fallback)noteFallback(NativeAdrenoPoolKind);return kIOReturnUnsupported;}
    const size_t pages=bytes/4096;
    /* Nearly every BO is one run; the room for more is made only when the free memory asks for it, outside the gate. */
    NativeAdrenoPoolGrant *grant=newGrant(1);
    unsigned result=NativeAdrenoPoolNoMetadata;
    if(grant) {
        IOLockLock(poolGate);
        result=gather(pages,limit,grant);
        IOLockUnlock(poolGate);
    }
    if(result==NeedsRuns) {
        IOFree(grant,grantBytes(1));
        grant=newGrant(NativeAdrenoPoolRunLimit(pages));
        result=NativeAdrenoPoolNoMetadata;
        if(grant) {
            IOLockLock(poolGate);
            result=gather(pages,limit,grant);
            IOLockUnlock(poolGate);
        }
    }
    if(result!=Served) {
        if(grant)IOFree(grant,grantBytes(grant->capacity));
        if(record_fallback)noteFallback(result);
        return result==NativeAdrenoPoolNoMetadata?kIOReturnNoMemory:kIOReturnNoResources;
    }
    /* Synchronously scrub EVERY dirty page (`clean==0`); pre-zeroed `clean==1` pages take 0 sync scrub! */
    for(uint32_t i=0;i<grant->count;++i) {
        NativeAdrenoPoolRun &run=grant->runs[i];
        const uint64_t totalRunPages=run.bytes/4096;
        const uint64_t scrubBytes=(uint64_t)run.scrub_pages*4096;
        const uint64_t cleanHitPages=(totalRunPages>=run.scrub_pages)?(totalRunPages-run.scrub_pages):0;
        if(cleanHitPages) {
            __atomic_fetch_add(&native_adreno_pool_zero_skip[0],1,__ATOMIC_RELAXED);
            __atomic_fetch_add(&native_adreno_pool_zero_skip[1],cleanHitPages<<2,__ATOMIC_RELAXED);
        }
        if(scrubBytes) {
            void *const scrubMap=static_cast<unsigned char *>(run.mapping)+(size_t)run.scrub_page_off*4096;
            const uint64_t began=mach_absolute_time();
            if(NativeAdrenoPoolScrub(scrubMap,(size_t)scrubBytes,run.viewed!=0)!=kIOReturnSuccess) {
                IOLockLock(poolGate);
                giveBack(grant,true,true);
                noteFree();
                IOLockUnlock(poolGate);
                IOFree(grant,grantBytes(grant->capacity));
                noteFallback(NativeAdrenoPoolScrubFailed);
                return kIOReturnIOError;
            }
            const uint64_t ticks=mach_absolute_time()-began;
            __atomic_fetch_add(&native_adreno_pool_zero[0],ticks,__ATOMIC_RELAXED);
            __atomic_fetch_add(&native_adreno_pool_zero[1],scrubBytes>>10,__ATOMIC_RELAXED);
            if(run.viewed) {
                __atomic_fetch_add(&native_adreno_pool_zero[2],ticks,__ATOMIC_RELAXED);
                __atomic_fetch_add(&native_adreno_pool_zero[3],scrubBytes>>10,__ATOMIC_RELAXED);
            }
        }
        run.viewed=0;
    }
    grant->references=1;grant->bytes=bytes;grant->owner_pid=owner_pid;
    IOLockLock(poolGate);
    alivePages+=pages;
    native_adreno_pool_state[4]=native_adreno_pool_state[4]+1;native_adreno_pool_state[5]=kib(alivePages);
    native_adreno_pool_state[6]=native_adreno_pool_state[6]+1;
    IOLockUnlock(poolGate);
    *out=grant;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoPoolAllocate(size_t bytes,uint64_t limit,bool write_combined,NativeAdrenoPoolGrant **out)
{
    return NativeAdrenoPoolAllocateForOwner(bytes,limit,write_combined,0u,false,true,out);
}
void NativeAdrenoPoolInvalidateOwner(uint32_t owner_pid)
{
    (void)owner_pid;
}
void NativeAdrenoPoolRetain(NativeAdrenoPoolGrant *grant)
{
    if(grant)__atomic_fetch_add(&grant->references,1,__ATOMIC_RELAXED);
}
void NativeAdrenoPoolRelease(NativeAdrenoPoolGrant *grant)
{
    if(!grant || __atomic_sub_fetch(&grant->references,1,__ATOMIC_ACQ_REL))return;
    const uint64_t pages=grant->bytes/4096;
    bool wokeDirty=false;
    IOLockLock(poolGate);
    alivePages-=pages<alivePages?pages:alivePages;
    native_adreno_pool_state[4]=native_adreno_pool_state[4]?native_adreno_pool_state[4]-1:0;
    native_adreno_pool_state[5]=kib(alivePages);
    const bool viewed=__atomic_load_n(&grant->viewed,__ATOMIC_RELAXED)!=0;
    const bool untracked=__atomic_load_n(&grant->untracked,__ATOMIC_RELAXED)!=0;
    if(__atomic_load_n(&grant->retired,__ATOMIC_RELAXED) || (untracked && !recyclesViewed())) {
        retiredPages+=pages;
        native_adreno_pool_state[8]=native_adreno_pool_state[8]+1;native_adreno_pool_state[9]=kib(retiredPages);
    } else {
        giveBack(grant,viewed,true);
        wokeDirty=true;
        native_adreno_pool_state[7]=native_adreno_pool_state[7]+1;
        if(viewed && !untracked)native_adreno_pool_views[3]=native_adreno_pool_views[3]+1;
        noteFree();
    }
    IOLockUnlock(poolGate);
    IOFree(grant,grantBytes(grant->capacity));
    if(wokeDirty) {
        if(void (*fn)(void)=__atomic_load_n(&dirtyNotifier,__ATOMIC_ACQUIRE))fn();
    }
}
void NativeAdrenoPoolNoteView(NativeAdrenoPoolGrant *grant,bool tracked)
{
    if(!grant)return;
    __atomic_store_n(&grant->viewed,(uint8_t)1,__ATOMIC_RELAXED);
    if(!tracked)__atomic_store_n(&grant->untracked,(uint8_t)1,__ATOMIC_RELAXED);
    __atomic_fetch_add(&native_adreno_pool_views[tracked?0:1],1,__ATOMIC_RELAXED);
}
extern "C" void NativeAdrenoPoolViewClosed(void *grant)
{
    __atomic_fetch_add(&native_adreno_pool_views[2],1,__ATOMIC_RELAXED);
    NativeAdrenoPoolRelease(static_cast<NativeAdrenoPoolGrant *>(grant));
}
void NativeAdrenoPoolRetire(NativeAdrenoPoolGrant *grant)
{
    if(grant)__atomic_store_n(&grant->retired,(uint8_t)1,__ATOMIC_RELAXED);
}
bool NativeAdrenoPoolContains(uint64_t physical,uint64_t bytes)
{
    if(!bytes)return false;
    for(const Range *range=__atomic_load_n(&ranges,__ATOMIC_ACQUIRE);range;range=__atomic_load_n(&range->next,__ATOMIC_ACQUIRE))
        if(physical<range->physical+(uint64_t)range->pages*4096 && range->physical<physical+bytes)return true;
    return false;
}
void NativeAdrenoPoolRegisterDirtyNotifier(void (*notify_fn)(void))
{
    __atomic_store_n(&dirtyNotifier,notify_fn,__ATOMIC_RELEASE);
}
size_t NativeAdrenoPoolScrubBackgroundBatch(size_t max_pages,bool urgent_only,size_t clean_reserve_pages)
{
    if(!max_pages)return 0;
    IOLock *const lock=__atomic_load_n(&poolGate,__ATOMIC_ACQUIRE);
    if(!lock)return 0;
    Range *picked=nullptr;
    size_t start=0,count=0;
    bool wasViewed=false;
    unsigned char *scrubMap=nullptr;
    IOLockLock(lock);
    /* Pass 1: urgently scrub recycled pages returned by freed BOs first! */
    if(recycledDirtyPages>0) {
        for(Range *range=ranges;range;range=range->next) {
            if(range->free_pages && findDirtyRun(*range,true,max_pages,&start,&count)) {picked=range;break;}
        }
    }
    /* Pass 2: pre-zero untouched cold free DRAM up to clean_reserve_pages (or all free DRAM when !urgent_only). */
    if(!picked && (!urgent_only || cleanPages<clean_reserve_pages)) {
        for(Range *range=ranges;range;range=range->next) {
            if(range->free_pages && findDirtyRun(*range,false,max_pages,&start,&count)) {picked=range;break;}
        }
    }
    if(picked && count>0) {
        fill(picked->used,start,count,true);
        const uint64_t wasRec=countBits(picked->recycled,start,count);
        recycledDirtyPages=(recycledDirtyPages>=wasRec)?(recycledDirtyPages-wasRec):0;
        fill(picked->recycled,start,count,false);
        wasViewed=scan(picked->viewed,start,start+count,true)<start+count;
        fill(picked->viewed,start,count,false);
        picked->free_pages-=count;
        freePages-=count;
        scrubMap=picked->mapping+start*4096;
        noteFree(false);
    }
    IOLockUnlock(lock);
    if(!picked || !count)return 0;
    const IOReturn rc=NativeAdrenoPoolScrub(scrubMap,count*4096,wasViewed);
    IOLockLock(lock);
    fill(picked->used,start,count,false);
    if(rc==kIOReturnSuccess) {
        fill(picked->clean,start,count,true);
        cleanPages+=count;
        __atomic_fetch_add(&native_adreno_pool_bg_zero[0],1,__ATOMIC_RELAXED);
        __atomic_fetch_add(&native_adreno_pool_bg_zero[1],(uint64_t)count<<2,__ATOMIC_RELAXED);
    } else {
        if(wasViewed)fill(picked->viewed,start,count,true);
    }
    picked->free_pages+=count;
    freePages+=count;
    noteFree(false);
    IOLockUnlock(lock);
    return (rc==kIOReturnSuccess)?count:0;
}
void NativeAdrenoPoolGetCleanStats(uint64_t *out_clean_kib,uint64_t *out_dirty_free_kib,uint64_t *out_recycled_dirty_kib)
{
    uint64_t cln=0,fr=0,rec=0;
    IOLock *const lock=__atomic_load_n(&poolGate,__ATOMIC_ACQUIRE);
    if(lock) {
        IOLockLock(lock);
        cln=cleanPages;fr=freePages;rec=recycledDirtyPages;
        IOLockUnlock(lock);
    }
    const uint64_t dirty=(fr>cln)?(fr-cln):0;
    if(out_clean_kib)*out_clean_kib=cln<<2;
    if(out_dirty_free_kib)*out_dirty_free_kib=dirty<<2;
    if(out_recycled_dirty_kib)*out_recycled_dirty_kib=rec<<2;
}
