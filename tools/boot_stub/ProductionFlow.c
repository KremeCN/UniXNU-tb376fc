// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "ProductionFlow.h"
_Static_assert(sizeof(MD_SEC_CONTEXT_V2)==480, "production context ABI");
static int valid(MD_RANGE r)
{ return r.base && r.size && r.size<=UINT64_MAX-r.base; }
static int contains(MD_RANGE a, MD_RANGE b)
{ return valid(a) && valid(b) && md_contains(a,b); }
static int overlaps(MD_RANGE a, MD_RANGE b)
{ return a.base<b.base+b.size && b.base<a.base+a.size; }
static int same(MD_RANGE a, MD_RANGE b)
{ return a.base==b.base && a.size==b.size; }
static PF_STATUS budget(const PF_INPUT *input, PF_OUTPUT *out, PF_OUTPUT *destination)
{
  PF_INPUT i;
  PF_OUTPUT result={0};
  MD_RANGE image, live[9], external[MD_MAX_EXTERNAL+2], original, output;
  if (!input || !out) return PF_INPUT_ERROR;
  i=*input;
  const IL_REQUEST *q=&i.request;
  const MD_SEC_CONTEXT_V2 *c=&q->Context;
  image=(MD_RANGE){(uintptr_t)i.image,i.backing};
  original=(MD_RANGE){(uintptr_t)input,sizeof(*input)};
  output=(MD_RANGE){(uintptr_t)out,sizeof(*out)};
  int internal_control = i.control_storage.base || i.control_storage.size;
  if (internal_control && (!contains(image,i.control_storage) ||
      !contains(i.control_storage,original) || !contains(i.control_storage,output) ||
      overlaps(i.control_storage,i.caller_stack)))
    return PF_INPUT_ERROR;
  if (!valid(image) || i.backing>SIZE_MAX || !contains(i.owned_image,image) ||
      !valid(original) || !contains(i.owned_out,output) ||
      !contains(i.owned_caller_stack,i.caller_stack) ||
      overlaps(original,output) || overlaps(original,i.caller_stack) ||
      overlaps(output,i.caller_stack) || (!internal_control && overlaps(image,original)) ||
      (!internal_control && overlaps(image,output)) ||
      (overlaps(image,i.caller_stack) && (!internal_control || !contains(image,i.caller_stack))) ||
      c->Magic!=MD_SEC_V2_MAGIC || c->Version!=2 || c->Bytes!=480 || c->Flags!=0 ||
      c->ExternalCount>MD_MAX_EXTERNAL || c->Legacy.ImageBase!=image.base ||
      c->Legacy.ImageSize!=image.size || q->FileOffset>image.size ||
      q->SecOffset>image.size || q->ContextOffset>image.size ||
      c->Legacy.ArenaOffset>image.size || !q->FileSize ||
      !same(c->PeFile,(MD_RANGE){image.base+q->FileOffset,q->FileSize}) ||
      !same(c->PeFile,i.complete_pe) || c->Sec.base!=image.base+q->SecOffset ||
      !c->Sec.size || c->Sec.size>q->SecCapacity ||
      i.reserved_bytes!=4096 || i.minimum_free_bytes<1048576)
    return PF_INPUT_ERROR;
  live[0]=(MD_RANGE){image.base+q->SecOffset,q->SecCapacity};
  live[1]=(MD_RANGE){image.base+q->ContextOffset,480};
  live[2]=(MD_RANGE){c->Legacy.StackBase,c->Legacy.StackSize};
  live[3]=(MD_RANGE){c->Legacy.Trace,32};
  live[4]=(MD_RANGE){image.base+c->Legacy.ArenaOffset,c->Legacy.ArenaSize};
  live[5]=c->Kernel; live[6]=c->Wrapper; live[7]=c->PeFile; live[8]=c->Fd;
  for (unsigned n=0;n<9;n++) {
    if (!contains(image,live[n])) return PF_LAYOUT_ERROR;
    for (unsigned k=0;k<n;k++)
      if (overlaps(live[n],live[k])) return PF_LAYOUT_ERROR;
    if (internal_control && (overlaps(live[n],i.control_storage) ||
        overlaps(live[n],i.caller_stack))) return PF_LAYOUT_ERROR;
  }
  external[0]=c->Fdt; external[1]=c->Initrd;
  for (unsigned n=0;n<MD_MAX_EXTERNAL;n++) {
    external[n+2]=c->External[n];
    if (n>=c->ExternalCount && (external[n+2].base || external[n+2].size ||
        i.owned_external[n].base || i.owned_external[n].size)) return PF_INPUT_ERROR;
  }
  for (unsigned n=0;n<c->ExternalCount+2;n++) {
    MD_RANGE r=external[n], owned=n==0 ? i.owned_fdt :
      n==1 ? i.owned_initrd : i.owned_external[n-2];
    if (n==1 && !r.base && !r.size) {
      if (owned.base || owned.size) return PF_INPUT_ERROR;
      continue;
    }
    if (!contains(owned,r) || overlaps(r,image) || overlaps(r,original) ||
        overlaps(r,output) || overlaps(r,i.caller_stack)) return PF_INPUT_ERROR;
    for (unsigned k=0;k<n;k++)
      if (external[k].size && overlaps(r,external[k])) return PF_INPUT_ERROR;
  }
  /* PE entry is not known until il_load parses it; use the contained SEC
   * start as a layout witness only, never as an executable entry assertion. */
  if (q->VectorRva>c->Sec.size || c->Sec.size-q->VectorRva<2048 ||
      !md_sec_layout_v2(c,live[1].base,c->Sec.base,c->Sec.base+q->VectorRva,
                        56,&result.layout) ||
      result.layout.free_memory.size<i.minimum_free_bytes) return PF_LAYOUT_ERROR;
  result.sec_capacity=q->SecCapacity; result.context_bytes=480;
  result.stack_bytes=c->Legacy.StackSize; result.trace_bytes=32;
  *destination=result;
  return PF_OK;
}
PF_STATUS pf_budget(const PF_INPUT *input, PF_OUTPUT *out)
{ return budget(input,out,out); }
PF_STATUS pf_prepare(const PF_INPUT *input, PF_OUTPUT *out)
{
  PF_OUTPUT result;
  PF_STATUS status=budget(input,out,&result);
  if (status!=PF_OK) return status;
  PF_INPUT i=*input;
  if (il_load(i.image,i.backing,&i.request,&result.loaded)!=1) return PF_PE_ERROR;
  *out=result;
  return PF_OK;
}
