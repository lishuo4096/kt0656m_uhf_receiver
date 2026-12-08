#include "main.h"
#include "rx_config.h"
#include <string.h>
#define CONFIG_BASE 0x0801FE00UL
#define CONFIG_MAGIC 0x55484632UL
typedef struct { uint32_t magic, version, sequence; RxConfig data; uint32_t crc; } Record;
static uint32_t image[FLASH_PAGE_SIZE/4U];
static int active = -1;
static uint32_t sequence;
_Static_assert(sizeof(Record) < FLASH_PAGE_SIZE-4U, "Configuration must fit one flash page");
static uint32_t checksum(const uint8_t *p, unsigned len)
{
    uint32_t v = 2166136261UL;
    while (len--) v = (v ^ *p++) * 16777619UL;
    return v;
}
static int valid(const Record *r)
{
    if (r->magic != CONFIG_MAGIC || r->version != 1U ||
        *(const uint32_t *)((uintptr_t)r + FLASH_PAGE_SIZE-4U) != 0x434F4D54UL ||
        r->crc != checksum((const uint8_t *)r, (unsigned)((const uint8_t *)&r->crc-(const uint8_t *)r))) return 0;
    for (unsigned i=0;i<2;i++)
        if (r->data.idx[i]>=16U || r->data.volume[i]>31U || r->data.mute[i]>1U || r->data.enabled[i]>1U) return 0;
    return r->data.amp_mode<=2U && r->data.audio_48k<=1U;
}
void Config_Defaults(RxConfig *c)
{
    memset(c,0,sizeof(*c));
    c->volume[0]=c->volume[1]=31;
    c->enabled[0]=c->enabled[1]=1;
    c->brightness=32; c->amp_mode=2;
}
int Config_Load(RxConfig *c)
{
    const Record *a=(const Record *)CONFIG_BASE;
    const Record *b=(const Record *)(CONFIG_BASE+FLASH_PAGE_SIZE);
    int va=valid(a), vb=valid(b);
    active=-1; sequence=0;
    if (va) active=0;
    if (vb && (!va || (int32_t)(b->sequence-a->sequence)>0)) active=1;
    if (active<0) { Config_Defaults(c); return -1; }
    const Record *r=active ? b : a;
    *c=r->data; sequence=r->sequence; return 0;
}
int Config_Save(const RxConfig *c)
{
    unsigned target=active==0 ? 1U : 0U;
    uint32_t address=CONFIG_BASE+target*FLASH_PAGE_SIZE, error=0;
    memset(image,0xFF,sizeof(image));
    Record *r=(Record *)image;
    r->magic=CONFIG_MAGIC; r->version=1; r->sequence=sequence+1U;
    r->data=*c;
    r->crc=checksum((uint8_t *)r,(unsigned)((uint8_t *)&r->crc-(uint8_t *)r));
    image[FLASH_PAGE_SIZE/4U-1U]=0x434F4D54UL; /* programmed last; CRC rejects torn records */
    FLASH_EraseInitTypeDef erase={0};
    erase.TypeErase=FLASH_TYPEERASE_PAGEERASE;
    erase.PageAddress=address; erase.NbPages=1;
    if (HAL_FLASH_Unlock()!=HAL_OK) return -1;
    HAL_StatusTypeDef st=HAL_FLASH_Erase(&erase,&error);
    if (st==HAL_OK) st=HAL_FLASH_Program(FLASH_TYPEPROGRAM_PAGE,address,image);
    /* Puya HAL 1.1.1 returns early on programming failure with its software lock held. */
    if (st!=HAL_OK) __HAL_UNLOCK(&pFlash);
    HAL_FLASH_Lock();
    if (st!=HAL_OK || !valid((const Record *)address) || memcmp((const void *)address,image,sizeof(image))) return -1;
    active=(int)target; sequence=r->sequence; return 0;
}
