/*
 * SGI IP30 System Controller
 *
 * This device implements the IP30-specific system configuration registers
 * that IRIX uses to detect CPU count, configuration, and memory coherency.
 *
 * Based on MAME's octane.cpp implementation
 */

#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/resettable.h"
#include "hw/qdev-properties.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qom/object.h"

#define TYPE_SGI_IP30_SYSCTL "sgi-ip30-sysctl"
OBJECT_DECLARE_SIMPLE_TYPE(SGIIP30SysCtlState, SGI_IP30_SYSCTL)

/* IP30 System Configuration Register Offsets */
#define REG_CPU_STATUS      0x00  /* CPU configuration and status */
#define REG_CPU_COUNT       0x04  /* Number of CPUs present */
#define REG_CPU_ID          0x08  /* CPU ID register */
#define REG_MEMORY_CONFIG   0x10  /* Memory controller configuration */
#define REG_COHERENCY_CTL   0x14  /* Cache coherency control */

struct SGIIP30SysCtlState {
    SysBusDevice parent_obj;
    
    MemoryRegion iomem;
    
    /* Configuration */
    uint32_t cpu_count;
    uint32_t cpu_type;
    
    /* Registers */
    uint32_t memory_config;
    uint32_t coherency_control;
};

static uint64_t sgi_ip30_sysctl_read(void *opaque, hwaddr addr, unsigned size)
{
    SGIIP30SysCtlState *s = SGI_IP30_SYSCTL(opaque);
    uint32_t val = 0;
    
    switch (addr) {
    case REG_CPU_STATUS:
        /* Return CPU configuration status
         * Bits 0-3: CPU count
         * Bits 4-7: CPU type (0x01 = R10000 family)
         * Bits 8+: Status flags
         */
        val = s->cpu_count | (s->cpu_type << 4);
        qemu_log_mask(LOG_UNIMP, "sgi_ip30_sysctl: cpu_status read: 0x%08x "
                      "(count=%d, type=%d)\n", val, s->cpu_count, s->cpu_type);
        break;
        
    case REG_CPU_COUNT:
        /* Return number of active CPUs */
        val = s->cpu_count;
        qemu_log_mask(LOG_UNIMP, "sgi_ip30_sysctl: cpu_count read: %d\n", val);
        break;
        
    case REG_CPU_ID:
        /* Return CPU ID for the currently executing CPU
         * R10000 = 0x00091000
         * R12000 = 0x000e1000
         * R14000 = 0x00341000
         * R16000 = 0x00441000
         */
        val = 0x00341000;  /* Default to R14000 */
        qemu_log_mask(LOG_UNIMP, "sgi_ip30_sysctl: cpu_id read: 0x%08x\n", val);
        break;
        
    case REG_MEMORY_CONFIG:
        val = s->memory_config;
        qemu_log_mask(LOG_UNIMP, "sgi_ip30_sysctl: memory_config read: 0x%08x\n", val);
        break;
        
    case REG_COHERENCY_CTL:
        val = s->coherency_control;
        qemu_log_mask(LOG_UNIMP, "sgi_ip30_sysctl: coherency_ctl read: 0x%08x\n", val);
        break;
        
    default:
        qemu_log_mask(LOG_UNIMP, "sgi_ip30_sysctl: unimplemented read @ 0x%"
                      HWADDR_PRIx "\n", addr);
        break;
    }
    
    return val;
}

static void sgi_ip30_sysctl_write(void *opaque, hwaddr addr, uint64_t val,
                                   unsigned size)
{
    SGIIP30SysCtlState *s = SGI_IP30_SYSCTL(opaque);
    
    switch (addr) {
    case REG_MEMORY_CONFIG:
        s->memory_config = val;
        qemu_log_mask(LOG_UNIMP, "sgi_ip30_sysctl: memory_config write: 0x%08x\n",
                      (uint32_t)val);
        break;
        
    case REG_COHERENCY_CTL:
        s->coherency_control = val;
        qemu_log_mask(LOG_UNIMP, "sgi_ip30_sysctl: coherency_ctl write: 0x%08x\n",
                      (uint32_t)val);
        /* TODO: Implement cache coherency protocol based on control register */
        break;
        
    default:
        qemu_log_mask(LOG_UNIMP, "sgi_ip30_sysctl: unimplemented write @ 0x%"
                      HWADDR_PRIx " value 0x%" PRIx64 "\n", addr, val);
        break;
    }
}

static const MemoryRegionOps sgi_ip30_sysctl_ops = {
    .read = sgi_ip30_sysctl_read,
    .write = sgi_ip30_sysctl_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void sgi_ip30_sysctl_realize(DeviceState *dev, Error **errp)
{
    SGIIP30SysCtlState *s = SGI_IP30_SYSCTL(dev);
    
    memory_region_init_io(&s->iomem, OBJECT(s), &sgi_ip30_sysctl_ops, s,
                          "sgi-ip30-sysctl", 0x100);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
}

static void sgi_ip30_sysctl_reset(Object *obj, ResetType type)
{
    SGIIP30SysCtlState *s = SGI_IP30_SYSCTL(obj);
    
    /* Initialize to safe defaults */
    s->memory_config = 0x00000000;
    s->coherency_control = 0x00000001;  /* Enable basic coherency */
}

static Property sgi_ip30_sysctl_properties[] = {
    DEFINE_PROP_UINT32("cpu-count", SGIIP30SysCtlState, cpu_count, 1),
    DEFINE_PROP_UINT32("cpu-type", SGIIP30SysCtlState, cpu_type, 0x01),
};

static void sgi_ip30_sysctl_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    
    dc->realize = sgi_ip30_sysctl_realize;
    rc->phases.hold = sgi_ip30_sysctl_reset;
    device_class_set_props(dc, sgi_ip30_sysctl_properties);
}

static const TypeInfo sgi_ip30_sysctl_info = {
    .name          = TYPE_SGI_IP30_SYSCTL,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SGIIP30SysCtlState),
    .class_init    = sgi_ip30_sysctl_class_init,
};

static void sgi_ip30_sysctl_register_types(void)
{
    type_register_static(&sgi_ip30_sysctl_info);
}

type_init(sgi_ip30_sysctl_register_types)
