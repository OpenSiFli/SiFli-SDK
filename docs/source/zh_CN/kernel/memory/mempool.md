# 静态内存池（`rt_mempool`）

静态定长内存池（`RT_USING_MEMPOOL`，默认开启）将一块连续内存预先切分为若干大小完全相同的块，适合高频申请和释放**固定大小**的数据对象（如消息包、通信帧、事件描述符）。

- **零外部碎片**：所有块尺寸固定，分配与释放均为常数时间，不会产生碎片。
- **极低额外开销**：每块仅额外占用 `1` 个指针（`sizeof(rt_uint8_t *)`，32 位下为 `4 B`）用于内部空闲链表。
- **支持线程阻塞等待**：池中无空闲块时，`rt_mp_alloc()` 可按指定超时时间挂起当前线程，待其他线程调用 `rt_mp_free()` 归还块后自动唤醒。

---

## 使用示例

静态初始化（`rt_mp_init`）时，缓冲区大小需为每个块额外预留 1 个指针大小（`sizeof(rt_uint8_t *)`）用于内部空闲链表：

```c
#include <rtthread.h>

#define MSG_BLOCK_SIZE   64
#define MSG_BLOCK_COUNT  32

static struct rt_mempool s_msg_mp;
ALIGN(4) static uint8_t s_msg_mp_buf[(MSG_BLOCK_SIZE + sizeof(rt_uint8_t *)) * MSG_BLOCK_COUNT];

void msg_mempool_example(void)
{
    /* 方式 A：使用静态缓冲区初始化（也可调用 rt_mp_create 从系统主堆动态创建） */
    rt_err_t err = rt_mp_init(&s_msg_mp, "msg_mp",
                              s_msg_mp_buf, sizeof(s_msg_mp_buf), MSG_BLOCK_SIZE);
    RT_ASSERT(err == RT_EOK);

    /* 申请 1 个固定块；若池已满则最多等待 100 个 Tick（传 RT_WAITING_NO 则立即返回） */
    void *blk = rt_mp_alloc(&s_msg_mp, 100);
    if (blk != RT_NULL)
    {
        rt_memset(blk, 0, MSG_BLOCK_SIZE);
        /* 归还内存块；若有线程正在等待该池，会自动唤醒等待线程 */
        rt_mp_free(blk);
    }

    rt_mp_detach(&s_msg_mp);
}
```

> **注意**：在中断服务函数（ISR）中如需从 `rt_mempool` 取块，`time` 参数**必须**传入 `RT_WAITING_NO`（即 `0`），禁止在中断中阻塞等待。

---

## API 参考

| 函数原型 | 说明 |
| :--- | :--- |
| `rt_err_t rt_mp_init(struct rt_mempool *mp, const char *name, void *start, rt_size_t size, rt_size_t block_size)` | 使用静态提供的缓冲区 `[start, start + size)` 初始化定长内存池，单块有效大小为 `block_size`。 |
| `rt_err_t rt_mp_detach(struct rt_mempool *mp)` | 脱离由 `rt_mp_init()` 初始化的静态内存池（函数自身返回 `RT_EOK`），并以线程错误码 `-RT_ERROR` 唤醒所有等待该池的挂起线程（使其 `rt_mp_alloc()` 返回 `RT_NULL`）。 |
| `rt_mp_t rt_mp_create(const char *name, rt_size_t block_count, rt_size_t block_size)` | 从系统动态主堆分配并创建包含 `block_count` 个 `block_size` 大小块的内存池，失败返回 `RT_NULL`。 |
| `rt_err_t rt_mp_delete(rt_mp_t mp)` | 删除由 `rt_mp_create()` 创建的内存池并释放其占用的主堆内存。 |
| `void *rt_mp_alloc(rt_mp_t mp, rt_int32_t time)` | 申请 1 个内存块。`time` 为无块时的等待 Tick 数：`RT_WAITING_NO`（`0`）不等待立即返回 `RT_NULL`，`RT_WAITING_FOREVER`（`-1`）一直等待直至有块可用。 |
| `void rt_mp_free(void *block)` | 将内存块归还至所属内存池，若有挂起等待线程则自动唤醒队首线程。 |
