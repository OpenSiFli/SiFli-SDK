/*
 * SPDX-FileCopyrightText: 2022-2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include "drivers/audio.h"
#include "ipc/ringbuffer.h"
#include "bf0_mbox_common.h"
#include "audio_mem.h"
#include "drv_io.h"
#include "audioproc.h"
#include "mem_section.h"
#include "audio_server.h"
#include "sdfilter.h"

#define DBG_TAG           "pdm_mic"
#define DBG_LVL           LOG_LVL_INFO
#include "log.h"

#if defined (__CC_ARM) || defined (__ARMCC_VERSION)
    #error "only support for gcc compiler"
#endif

extern int get_pdm_volume();
extern int Set_pdm_gain(int8_t value);

#define SAVE_ANYKA_OUTPUT_BY_DUMP   0

#define PDM_DELAY_SAMPLES       0
#define PDM_STEREO_DELAY_BYTES (PDM_DELAY_SAMPLES * 2 * 2)
#define PDM1_AFTER_PDM2         1 //delete this if PDM2 after PDM1


#if defined(PKG_USING_ELEVOC) || defined(PKG_USING_SOUNDPLUS)
    #define PDM_MOMO_FRAME_SIZE     480
#else
    #define PDM_MOMO_FRAME_SIZE     320
#endif
#define PDM_STREO_FRAME_SIZE    (PDM_MOMO_FRAME_SIZE * 2)
#define PDM_4MIC_FRAME_SIZE     (PDM_STREO_FRAME_SIZE * 2)

#define PDM1_DEVICE_HNAME   "pdm1"
#define PDM2_DEVICE_HNAME   "pdm2"
#define PDM_THREAD_NAME     "pdm_4mic"
#define DELAY_SAMPLE    10

#define PDM_THREAD_STACK_SIZE    (4*1024)
#define PDM_THREAD_PRIORITY      10
#define AUD_TEST_FLEN       (0x80000)

#define MIC_RECORD_FILE     "/pdm_dump.wav"
#define ANYKA_OUTPUT_FILE   "/anyka_output.wav"

#define RX_EVT_PDM1     (1 << 0)
#define RX_EVT_PDM2     (1 << 1)
#define RX_EVT_EXIT     (1 << 2)

#define SPEAKER_CACHE_SIZE  4096


typedef struct
{
    uint8_t riff[4];
    uint32_t lenth;
    uint8_t wave[4];
    uint8_t fmt[4];
    uint32_t size1;
    uint16_t fmt_tag;
    uint16_t channel;
    uint32_t sampleRate;
    uint32_t bytePerSec;
    uint16_t blockAlign;
    uint16_t bitPerSample;
    uint8_t data[4];
    uint32_t size2;
} AUD_WAV_HDR_T;

static int pdm_status = 0;
static char pdm_interface[10];
static int total_channels = 0;
static int is_raw = 0;

static int old_pmd_volume;
static audio_client_t g_client = NULL;
static uint32_t data_raw_len = 0;
static uint32_t anyka_out_len = 0;
static int fd_dump = 0;
static int fd_output = 0;
static int fd_speaker = -1;
static int cache_full = 0;
static int last_len;
static uint8_t pcm[SPEAKER_CACHE_SIZE / 2];

L2_RET_BSS_SECT_BEGIN(data2)
ALIGN(4) uint8_t data_raw[0x300000] L2_RET_BSS_SECT(data2);
ALIGN(4) uint8_t anyka_output[0x100000] L2_RET_BSS_SECT(data2);
L2_RET_BSS_SECT_END

#define AUDIO_PSRAM_HEAP_SIZE   (0x200000)
L2_NON_RET_BSS_SECT_BEGIN(frambuf)
L2_NON_RET_BSS_SECT(frambuf, ALIGN(4) static uint8_t audio_psram_heap[AUDIO_PSRAM_HEAP_SIZE]);
L2_NON_RET_BSS_SECT_END
static struct rt_memheap audio_psram_memheap;

static int audio_psram_memheap_init(void)
{
    rt_memheap_init(&audio_psram_memheap, "audio_psram",
                    (void *)audio_psram_heap, sizeof(audio_psram_heap));
    return 0;
}
INIT_PREV_EXPORT(audio_psram_memheap_init);

void *audio_mem_malloc(uint32_t size)
{
    void *ptr = rt_memheap_alloc(&audio_psram_memheap, size);
    RT_ASSERT(ptr);
    return ptr;
}

void audio_mem_free(void *ptr)
{
    if (ptr)
        rt_memheap_free(ptr);
}

void *audio_mem_calloc(uint32_t count, uint32_t size)
{
    void *ptr = rt_memheap_calloc(&audio_psram_memheap, count, size);
    RT_ASSERT(ptr);
    return ptr;
}

void *audio_mem_realloc(void *mem_address, unsigned int newsize)
{
    return rt_memheap_realloc(&audio_psram_memheap, mem_address, newsize);
}

/** Mount file system if using NAND, as BT NVDS is save in file*/
#if defined(RT_USING_DFS)
#include "dfs_file.h"
#include "dfs_posix.h"
#include "drv_flash.h"
#define NAND_MTD_NAME    "root"

#ifdef RT_USING_MTD_NOR
    #define ADDR_MASK 0xFF000000
    #define register_fs_device(flash_base, offset, size, name) register_nor_device(flash_base, offset, size, name)
#elif defined(RT_USING_MTD_NAND)
    #define ADDR_MASK 0xFC000000
    #define register_fs_device(flash_base, offset, size, name) register_nand_device(flash_base, offset, size, name)
#else
    #define ADDR_MASK 0xFC000000
    #define register_fs_device(flash_base, offset, size, name)
#endif

int mnt_init(void)
{
    //TODO: how to get base address
    register_fs_device(FS_REGION_START_ADDR & (ADDR_MASK), FS_REGION_START_ADDR - (FS_REGION_START_ADDR & (ADDR_MASK)), FS_REGION_SIZE, NAND_MTD_NAME);
    if (dfs_mount(NAND_MTD_NAME, "/", "elm", 0, 0) == 0) // fs exist
    {
        rt_kprintf("mount fs on flash to root success\n");
    }
    else
    {
        // auto mkfs, remove it if you want to mkfs manual
        rt_kprintf("mount fs on flash to root fail\n");
        if (dfs_mkfs("elm", NAND_MTD_NAME) == 0)
        {
            rt_kprintf("make elm fs on flash sucess, mount again\n");
            if (dfs_mount(NAND_MTD_NAME, "/", "elm", 0, 0) == 0)
                rt_kprintf("mount fs on flash success\n");
            else
                rt_kprintf("mount to fs on flash fail\n");
        }
        else
            rt_kprintf("dfs_mkfs elm flash fail\n");
    }
    return RT_EOK;
}
INIT_ENV_EXPORT(mnt_init);
#endif

static void wav_fill_header(void *data, uint32_t size, uint8_t channel)
{
    AUD_WAV_HDR_T hdr;

    hdr.riff[0] = 'R';
    hdr.riff[1] = 'I';
    hdr.riff[2] = 'F';
    hdr.riff[3] = 'F';
    hdr.lenth = size + 36;
    hdr.wave[0] = 'W';
    hdr.wave[1] = 'A';
    hdr.wave[2] = 'V';
    hdr.wave[3] = 'E';
    hdr.fmt[0] = 'f';
    hdr.fmt[1] = 'm';
    hdr.fmt[2] = 't';
    hdr.fmt[3] = ' ';
    hdr.size1 = 16;
    hdr.fmt_tag = 1;
    hdr.channel = channel;
    hdr.sampleRate = 16000;
    hdr.blockAlign = 2;
    hdr.bitPerSample = 16;
    hdr.bytePerSec = hdr.sampleRate * hdr.channel * hdr.bitPerSample / 8;
    hdr.data[0] = 'd';
    hdr.data[1] = 'a';
    hdr.data[2] = 't';
    hdr.data[3] = 'a';
    hdr.size2 = size;

    memcpy(data, &hdr, 44);
}

static void wav_save_data(uint8_t *dst, uint32_t dst_size, const uint8_t *src, uint32_t src_size, uint32_t *current_offset)
{
    uint32_t offset = *current_offset;
    if (offset + src_size > dst_size)
    {
        return;
    }
    memcpy(dst + offset, src, src_size);
    *current_offset = offset + src_size;
}

/*
    this is anyka lib callback for dump data debug
*/
void anyka_dump_data(T_ECHO_DUMP_ITEM_ID item_id, T_S32 size, T_pCVOID data, T_pCVOID meta, T_HANDLE cb_dump_param, T_U8 pathId)
{
    RT_ASSERT(is_raw == 0);
    if (item_id == ECHO_ITEM_ADC_STREAM)
    {
        wav_save_data(data_raw, sizeof(data_raw), (uint8_t *)data, size, &data_raw_len);
    }
#if SAVE_ANYKA_OUTPUT_BY_DUMP
    else if (item_id == ECHO_ITEM_NEAR_DENC)
    {

        wav_save_data(anyka_output, sizeof(anyka_output), (uint8_t *)data, size, &anyka_out_len);
    }
#endif
}


#include <finsh.h>
#include "audio_mp3ctrl.h"

static int mp3_callback_func(audio_server_callback_cmt_t cmd, void *callback_userdata, uint32_t reserved)
{
    if (as_callback_cmd_play_to_end == cmd)
    {
        pdm_status = 0;
    }
    return 0;
}

void write_data_to_file(int fd, uint8_t *data, uint32_t data_len)
{
    uint32_t offset = 0;
    while (data_len > 512)
    {
        rt_kprintf("write to file\n");
        write(fd, data + offset, 512);
        offset += 512;
        data_len -= 512;
    }
    if (data_len > 0)
    {
        write(fd, data + offset, data_len);
    }
}
static int mic_callback(audio_server_callback_cmt_t cmd, void *callback_userdata, uint32_t reserved)
{
    //audio_client_t client = *((audio_client_t *)callback_userdata);
    if (cmd == as_callback_cmd_data_coming)
    {
        audio_server_coming_data_t *p = (audio_server_coming_data_t *)reserved;
        if (is_raw)
        {
            if (total_channels == 4)
            {
                RT_ASSERT(p->data_len == PDM_4MIC_FRAME_SIZE);
                LOG_I("raw pdm %d stereo data comming len=%d", p->reserved, p->data_len);
                wav_save_data(data_raw, sizeof(data_raw), p->data, p->data_len, &data_raw_len);
            }
            else if (total_channels == 2)
            {
                RT_ASSERT(p->data_len == PDM_STREO_FRAME_SIZE);
                LOG_I("raw pdm %d stereo data comming len=%d", p->reserved, p->data_len);
                wav_save_data(data_raw, sizeof(data_raw), p->data, p->data_len, &data_raw_len);
            }
            else
            {
                RT_ASSERT(p->data_len == PDM_MOMO_FRAME_SIZE);
                LOG_I("raw pdm %d mono data comming len=%d", p->reserved, p->data_len);
                wav_save_data(data_raw, sizeof(data_raw), p->data, p->data_len, &data_raw_len);
            }
        }
        else
        {
#if !SAVE_ANYKA_OUTPUT_BY_DUMP
            //RT_ASSERT(p->data_len == 320);
            //LOG_I("anyka pdm %d data comming len=%d", p->reserved, p->data_len);
            wav_save_data(anyka_output, sizeof(anyka_output), p->data, p->data_len, &anyka_out_len);
#endif
        }
    }
    else if (cmd == as_callback_cmd_cache_half_empty || cmd == as_callback_cmd_cache_empty)
    {
        if (!g_client)
        {
            rt_kprintf("no g_client=%p\n", g_client);
            return 0;
        }

        if (cache_full)
        {
            int rewritted = audio_write(g_client, (uint8_t *)pcm, last_len);
            if (rewritted == 0)
            {
                return 0;
            }
            else if (rewritted > 0)
            {
                cache_full = 0;
            }
            else
            {
                return 0;
            }
        }
        if (fd_speaker >= 0)
        {
            for (int i = 0; i < SPEAKER_CACHE_SIZE / sizeof(pcm); i++)
            {
                int len = read(fd_speaker, (void *)pcm, sizeof(pcm));
                if (len < 0)
                {
                    rt_kprintf("read pcm error\n");
                    break;
                }
                if (len < sizeof(pcm))
                {
                    lseek(fd_speaker, 0, SEEK_SET);
                    if (len == 0)
                    {
                        continue;
                    }
                }

                int writted = audio_write(g_client, (uint8_t *)pcm, len);
                if (writted == 0)
                {
                    cache_full = 1;
                    last_len = len;
                    break;
                }
                if (writted < 0)
                    break;
            }
        }
    }

    return 0;
}

static void pdm(uint8_t argc, char **argv)
{
    int val = 90;
    char *value = NULL;
    uint32_t samplerate = 16000;

    if (argc < 2)
    {
        rt_kprintf("no command: \r\n");
        return;
    }

    if ((!strcmp(argv[1], "open") || !strcmp(argv[1], "open_with_spk")) && (pdm_status == 0) && argc >= 5)
    {
        if (!strcmp(argv[1], "open_with_spk"))
        {
            cache_full = 0;
            fd_speaker = open("/10086.pcm", O_RDONLY | O_BINARY);
            if (fd_speaker < 0)
            {
                rt_kprintf("cat file pcm file file");
            }
        }
        pdm_status = 1;
        strncpy(pdm_interface, argv[2], sizeof(pdm_interface));
        total_channels = atoi(argv[3]);
        is_raw = 0;
        if (!strcmp(argv[4], "raw"))
        {
            is_raw = 1;
            wav_fill_header(data_raw, 0, total_channels);
        }
        else
        {
            wav_fill_header(data_raw, 0, total_channels);
            wav_fill_header(anyka_output, 0, 1);
        }

        data_raw_len = sizeof(AUD_WAV_HDR_T);
        anyka_out_len = data_raw_len;
        rt_kprintf("PDM opened at %d Hz\r\n", samplerate);

        audio_parameter_t pa = {0};

        pa.write_bits_per_sample = 16;
        pa.write_cache_size = SPEAKER_CACHE_SIZE;
        pa.write_channnel_num = 1;
        pa.write_samplerate = 16000;
        pa.read_bits_per_sample = 16;
        pa.read_samplerate = 16000;
        if (!strcmp(pdm_interface, "pdm1"))
        {
            pa.read_which_mic = AUDIO_MIC0_ONLY;
        }
        else if (!strcmp(pdm_interface, "pdm2"))
        {
            pa.read_which_mic = AUDIO_MIC1_ONLY;
        }
        else
        {
            pa.read_which_mic = AUDIO_MIC_ALL;
        }
        if (total_channels == 4)
        {
            pa.read_which_mic = AUDIO_MIC_ALL;
        }
        if (!is_raw)
        {
            pa.is_need_3a = 1;
        }
        pa.read_channnel_num = 1;
        if (total_channels == 2 || total_channels == 4)
        {
            pa.read_channnel_num = 2; // each PDM is stereo
            if (argc > 5)
            {
                pa.enable_mic_ssl = 1;
            }
            if (argc > 6)
            {
                val = atoi(argv[6]);
            }
        }
        if (fd_speaker >= 0)
        {
            g_client = audio_open(AUDIO_TYPE_LOCAL_RECORD, AUDIO_TXRX, &pa, mic_callback, &g_client);
        }
        else
        {
            g_client = audio_open(AUDIO_TYPE_LOCAL_RECORD, AUDIO_RX, &pa, mic_callback, &g_client);
        }
        LOG_I("g_client=%p", g_client);
        old_pmd_volume = get_pdm_volume();
        Set_pdm_gain(val);
        return;
    }

    if (strcmp(argv[1], "close") == 0 && (pdm_status == 1))
    {
        pdm_status = 0;
        Set_pdm_gain(old_pmd_volume);
        audio_close(g_client);
        g_client = NULL;

        if (fd_speaker >= 0)
        {
            close(fd_speaker);
            fd_speaker = -1;
            cache_full = 0;
            last_len = 0;
        }

        if (is_raw)
        {
            wav_fill_header(data_raw, data_raw_len - 44, total_channels);
        }
        else
        {
            wav_fill_header(data_raw, data_raw_len - 44, total_channels);
            wav_fill_header(anyka_output, anyka_out_len - 44, 1);
        }

        fd_dump = open(MIC_RECORD_FILE, O_RDWR | O_CREAT | O_TRUNC | O_BINARY);
        RT_ASSERT(fd_dump >= 0);
        write_data_to_file(fd_dump, data_raw, data_raw_len);
        close(fd_dump);

        if (!is_raw)
        {
            fd_output = open(ANYKA_OUTPUT_FILE, O_RDWR | O_CREAT | O_TRUNC | O_BINARY);
            RT_ASSERT(fd_output >= 0);
            write_data_to_file(fd_output, anyka_output, anyka_out_len);
            close(fd_output);
        }
        rt_kprintf("PDM closed\r\n");
    }

    if (strcmp(argv[1], "stop") == 0 && (pdm_status == 1))
    {
        pdm_status = 0;
        Set_pdm_gain(old_pmd_volume);
        audio_close(g_client);
        g_client = NULL;

        if (fd_speaker >= 0)
        {
            close(fd_speaker);
            fd_speaker = -1;
            cache_full = 0;
            last_len = 0;
        }

        if (is_raw)
        {
            wav_fill_header(data_raw, data_raw_len - 44, total_channels);
        }
        else
        {
            wav_fill_header(data_raw, data_raw_len - 44, total_channels);
            wav_fill_header(anyka_output, anyka_out_len - 44, 1);
        }

        rt_kprintf("PDM stopped\r\n");
    }

    if (strcmp(argv[1], "play") == 0 && (pdm_status == 0))
    {
        pdm_status = 2;
        audio_server_set_private_volume(AUDIO_TYPE_LOCAL_MUSIC, 15);
        mp3ctrl_handle handle = mp3ctrl_open_buffer(AUDIO_TYPE_LOCAL_MUSIC, anyka_output, anyka_out_len, mp3_callback_func, NULL);
        if (handle)
        {
            mp3ctrl_play(handle);
            for (int i = 0; i < 1000; i++)
            {
                if (pdm_status == 0)
                {
                    break;
                }
                rt_thread_mdelay(1000);
            }
            mp3ctrl_close(handle);
        }
        else
        {
            rt_kprintf("no anyka out file\n");
        }
        pdm_status = 0;
        return;
    }
}
MSH_CMD_EXPORT(pdm, PDM recording control);

int main(void)
{
    rt_kprintf("----4mic Record Example.\n");

#ifdef SF32LB56X
    HAL_PIN_Set(PAD_PA69, PDM1_CLK, PIN_NOPULL, 1);
    HAL_PIN_Set(PAD_PA64, PDM1_DATA, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_PA73, PDM2_CLK, PIN_NOPULL, 1);
    HAL_PIN_Set(PAD_PA71, PDM2_DATA, PIN_PULLDOWN, 1);
#endif

#ifdef SF32LB57X
    HAL_PIN_Set(PAD_PA20, PDM1_CLK, PIN_NOPULL, 1);
    HAL_PIN_Set(PAD_PA21, PDM1_DATA, PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_PA52, PDM2_CLK, PIN_NOPULL, 1);
    HAL_PIN_Set(PAD_PA53, PDM2_DATA, PIN_PULLDOWN, 1);
#endif

    while (1)
    {
        rt_thread_mdelay(10000);
    }
    return 0;
}
