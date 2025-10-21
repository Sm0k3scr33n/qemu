/*
 * SGI Memory Controller (MC) emulation
 *
 * Basic implementation for SGI IP30 systems
 */

#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/resettable.h"
#include "qemu/log.h"
#include "qom/object.h"

#define TYPE_SGI_MC "sgi-mc"
OBJECT_DECLARE_SIMPLE_TYPE(SGIMCState, SGI_MC)

/* MC register offsets */
#define MC_CPU_CONTROL          0x000
#define MC_WATCHDOG_TIMER       0x008
#define MC_SYS_ID               0x010
#define MC_RPU_COUNTER          0x018
#define MC_REFCNT_PRELOAD       0x020
#define MC_REFCNT               0x028
#define MC_GIO64_ARB_PARAM      0x030
#define MC_ARBITER_CPU_TIME     0x038
#define MC_ARBITER_BURST_TIME   0x040
#define MC_MEMCFG0              0x048
#define MC_MEMCFG1              0x050

struct SGIMCState {
    SysBusDevice parent_obj;
    
    MemoryRegion iomem;
    qemu_irq irq;
    
    /* MC registers */
    uint32_t cpu_control;
    uint32_t watchdog_timer;
    uint32_t sys_id;
    uint32_t rpu_counter;
    uint32_t refcnt_preload;
    uint32_t refcnt;
    uint32_t gio64_arb_param;
    uint32_t arbiter_cpu_time;
    uint32_t arbiter_burst_time;
    uint32_t memcfg0;
    uint32_t memcfg1;
};

static uint64_t sgi_mc_read(void *opaque, hwaddr addr, unsigned size)
{
    SGIMCState *s = SGI_MC(opaque);
    uint64_t val = 0;
    
    switch (addr) {
    case MC_CPU_CONTROL:
        val = s->cpu_control;
        break;
    case MC_WATCHDOG_TIMER:
        val = s->watchdog_timer;
        break;
    case MC_SYS_ID:
        val = s->sys_id;
        break;
    case MC_RPU_COUNTER:
        val = s->rpu_counter;
        break;
    case MC_REFCNT_PRELOAD:
        val = s->refcnt_preload;
        break;
    case MC_REFCNT:
        val = s->refcnt;
        break;
    case MC_GIO64_ARB_PARAM:
        val = s->gio64_arb_param;
        break;
    case MC_ARBITER_CPU_TIME:
        val = s->arbiter_cpu_time;
        break;
    case MC_ARBITER_BURST_TIME:
        val = s->arbiter_burst_time;
        break;
    case MC_MEMCFG0:
        val = s->memcfg0;
        break;
    case MC_MEMCFG1:
        val = s->memcfg1;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "sgi_mc: invalid read at 0x%" HWADDR_PRIx "\n", addr);
        break;
    }
    
    return val;
}

static void sgi_mc_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    SGIMCState *s = SGI_MC(opaque);
    
    switch (addr) {
    case MC_CPU_CONTROL:
        s->cpu_control = val;
        break;
    case MC_WATCHDOG_TIMER:
        s->watchdog_timer = val;
        break;
    case MC_SYS_ID:
        s->sys_id = val;
        break;
    case MC_RPU_COUNTER:
        s->rpu_counter = val;
        break;
    case MC_REFCNT_PRELOAD:
        s->refcnt_preload = val;
        break;
    case MC_REFCNT:
        s->refcnt = val;
        break;
    case MC_GIO64_ARB_PARAM:
        s->gio64_arb_param = val;
        break;
    case MC_ARBITER_CPU_TIME:
        s->arbiter_cpu_time = val;
        break;
    case MC_ARBITER_BURST_TIME:
        s->arbiter_burst_time = val;
        break;
    case MC_MEMCFG0:
        s->memcfg0 = val;
        break;
    case MC_MEMCFG1:
        s->memcfg1 = val;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "sgi_mc: invalid write at 0x%" HWADDR_PRIx " = 0x%" PRIx64 "\n", addr, val);
        break;
    }
}

static const MemoryRegionOps sgi_mc_ops = {
    .read = sgi_mc_read,
    .write = sgi_mc_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void sgi_mc_realize(DeviceState *dev, Error **errp)
{
    SGIMCState *s = SGI_MC(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    
    memory_region_init_io(&s->iomem, OBJECT(s), &sgi_mc_ops, s,
                          "sgi-mc", 0x1000);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
}

static void sgi_mc_reset(Object *obj, ResetType type)
{
    SGIMCState *s = SGI_MC(obj);
    
    /* Initialize MC registers to default values */
    s->cpu_control = 0;
    s->watchdog_timer = 0;
    s->sys_id = 0; /* Will be set based on system configuration */
    s->rpu_counter = 0;
    s->refcnt_preload = 0;
    s->refcnt = 0;
    s->gio64_arb_param = 0;
    s->arbiter_cpu_time = 0;
    s->arbiter_burst_time = 0;
    s->memcfg0 = 0;
    s->memcfg1 = 0;
}

static void sgi_mc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    
    dc->realize = sgi_mc_realize;
    rc->phases.hold = sgi_mc_reset;
    dc->desc = "SGI Memory Controller";
}

static const TypeInfo sgi_mc_info = {
    .name = TYPE_SGI_MC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SGIMCState),
    .class_init = sgi_mc_class_init,
};

static void sgi_mc_register_types(void)
{
    type_register_static(&sgi_mc_info);
}

type_init(sgi_mc_register_types)