/*
 * SGI HPC3 "High-performance Peripheral Controller" emulation
 *
 * The HPC3 is the primary I/O and DMA controller on SGI IP30 machines.
 * It provides:
 * - SCSI controllers (2 channels)
 * - Ethernet interface
 * - PBUS DMA channels (8 channels for audio, etc.)
 * - PIO configuration
 * - Interrupt management
 *
 * Based on MAME implementation and SGI documentation
 *
 * Copyright (c) 2025 [Author]
 * 
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include "qemu/osdep.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "hw/resettable.h"
#include "hw/misc/sgi_hpc3.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "trace.h"

/* HPC3 Register offsets - non-overlapping layout */
#define HPC3_SCSI_CONTROL(x)    (0x0000 + ((x) * 0x0020))  /* SCSI control */
#define HPC3_SCSI_CBP(x)        (0x0004 + ((x) * 0x0020))  /* SCSI current buffer ptr */
#define HPC3_SCSI_NBDP(x)       (0x0008 + ((x) * 0x0020))  /* SCSI next buffer desc ptr */
#define HPC3_SCSI_BC(x)         (0x000C + ((x) * 0x0020))  /* SCSI byte count */
#define HPC3_SCSI_COUNT(x)      (0x0010 + ((x) * 0x0020))  /* SCSI transfer count */
#define HPC3_SCSI_DMACFG(x)     (0x0014 + ((x) * 0x0020))  /* SCSI DMA config */
#define HPC3_SCSI_PIOCFG(x)     (0x0018 + ((x) * 0x0020))  /* SCSI PIO config */
#define HPC3_ENET_CONTROL       0x0100                      /* Ethernet control */
#define HPC3_ENET_MISC          0x0104                      /* Ethernet misc */
#define HPC3_ENET_RX_FIFO       0x0108                      /* Ethernet RX FIFO */
#define HPC3_ENET_TX_FIFO       0x010C                      /* Ethernet TX FIFO */
#define HPC3_PBUS_CONTROL(x)    (0x1000 + ((x) * 0x0100))  /* PBUS DMA control */
#define HPC3_PBUS_ADDR(x)       (0x1004 + ((x) * 0x0100))  /* PBUS DMA address */
#define HPC3_PBUS_DESCR(x)      (0x1008 + ((x) * 0x0100))  /* PBUS DMA descriptor */
#define HPC3_INTSTAT            0x2000                      /* Interrupt status */
#define HPC3_MISC               0x2004                      /* Miscellaneous control */
#define HPC3_CPU_AUX_CTRL       0x2008                      /* CPU auxiliary control */
#define HPC3_PIO_CONFIG_BASE    0x3000                      /* PIO configuration base */

/* HPC3 Control register bits */
#define HPC3_PBUS_CONTROL_DMAWRITE      0x80
#define HPC3_PBUS_CONTROL_DMAREAD       0x40
#define HPC3_PBUS_CONTROL_HIGHWATER     0x20
#define HPC3_PBUS_CONTROL_FIFO_BEGIN    0x10
#define HPC3_PBUS_CONTROL_FIFO_END      0x08
#define HPC3_PBUS_CONTROL_FLUSH         0x04
#define HPC3_PBUS_CONTROL_ACTIVE        0x02
#define HPC3_PBUS_CONTROL_DIRECTION     0x01

/* SCSI Control register bits */
#define HPC3_SCSI_CTRL_ENDIAN           0x02
#define HPC3_SCSI_CTRL_DIR              0x01

/* Interrupt status bits */
#define HPC3_INTSTAT_SCSI0              0x01
#define HPC3_INTSTAT_SCSI1              0x02
#define HPC3_INTSTAT_ENET               0x04
#define HPC3_INTSTAT_PBUS0              0x08
#define HPC3_INTSTAT_PBUS1              0x10
#define HPC3_INTSTAT_PBUS2              0x20
#define HPC3_INTSTAT_PBUS3              0x40
#define HPC3_INTSTAT_PBUS_ALL           0xF8

static void sgi_hpc3_update_irq(SGIHPC3State *s)
{
    /* Update SCSI interrupts */
    qemu_set_irq(s->scsi_irq[0], !!(s->intstat & HPC3_INTSTAT_SCSI0));
    qemu_set_irq(s->scsi_irq[1], !!(s->intstat & HPC3_INTSTAT_SCSI1));
    
    /* Update ethernet interrupt */
    qemu_set_irq(s->enet_irq, !!(s->intstat & HPC3_INTSTAT_ENET));
    
    /* Update DMA complete interrupt for PBUS channels */
    qemu_set_irq(s->dma_complete_irq, !!(s->intstat & HPC3_INTSTAT_PBUS_ALL));
}

static void sgi_hpc3_pbus_dma_timer(void *opaque)
{
    SGIHPC3PbusDma *dma = (SGIHPC3PbusDma *)opaque;
    SGIHPC3State *s = container_of(dma, SGIHPC3State, pbus_dma[0]);
    int channel = dma - &s->pbus_dma[0];
    
    if (dma->active) {
        /* Simulate DMA completion */
        dma->active = false;
        dma->control &= ~HPC3_PBUS_CONTROL_ACTIVE;
        
        /* Set interrupt bit for this channel */
        s->intstat |= (HPC3_INTSTAT_PBUS0 << channel);
        sgi_hpc3_update_irq(s);
        
        qemu_log_mask(LOG_UNIMP, "sgi_hpc3: PBUS DMA channel %d completed\n", channel);
    }
}

static uint64_t sgi_hpc3_read(void *opaque, hwaddr addr, unsigned size)
{
    SGIHPC3State *s = SGI_HPC3(opaque);
    uint64_t val = 0;
    
    switch (addr) {
    /* PBUS DMA registers - handle all in one range */
    case HPC3_PBUS_CONTROL(0) ... HPC3_PBUS_DESCR(7):
        {
            int channel = (addr - HPC3_PBUS_CONTROL(0)) / 0x100;
            int reg_offset = (addr - HPC3_PBUS_CONTROL(0)) % 0x100;
            
            if (reg_offset == 0) {
                val = s->pbus_dma[channel].control;
                qemu_log_mask(LOG_UNIMP, "sgi_hpc3: read PBUS DMA %d control = 0x%08x\n", 
                             channel, (uint32_t)val);
            } else if (reg_offset == 4) {
                val = s->pbus_dma[channel].cur_ptr;
                qemu_log_mask(LOG_UNIMP, "sgi_hpc3: read PBUS DMA %d address = 0x%08x\n", 
                             channel, (uint32_t)val);
            } else if (reg_offset == 8) {
                val = s->pbus_dma[channel].desc_ptr;
                qemu_log_mask(LOG_UNIMP, "sgi_hpc3: read PBUS DMA %d descriptor = 0x%08x\n", 
                             channel, (uint32_t)val);
            }
        }
        break;
        
    /* SCSI DMA registers */
    case HPC3_SCSI_CONTROL(0):
    case HPC3_SCSI_CONTROL(1):
        {
            int channel = (addr - HPC3_SCSI_CONTROL(0)) / 0x0100;
            val = s->scsi_dma[channel].ctrl;
            qemu_log_mask(LOG_UNIMP, "sgi_hpc3: read SCSI %d control = 0x%08x\n", 
                         channel, (uint32_t)val);
        }
        break;
        
    case HPC3_SCSI_CBP(0):
    case HPC3_SCSI_CBP(1):
        {
            int channel = (addr - HPC3_SCSI_CBP(0)) / 0x0100;
            val = s->scsi_dma[channel].cbp;
            qemu_log_mask(LOG_UNIMP, "sgi_hpc3: read SCSI %d CBP = 0x%08x\n", 
                         channel, (uint32_t)val);
        }
        break;
        
    case HPC3_SCSI_NBDP(0):
    case HPC3_SCSI_NBDP(1):
        {
            int channel = (addr - HPC3_SCSI_NBDP(0)) / 0x0100;
            val = s->scsi_dma[channel].nbdp;
            qemu_log_mask(LOG_UNIMP, "sgi_hpc3: read SCSI %d NBDP = 0x%08x\n", 
                         channel, (uint32_t)val);
        }
        break;
        
    case HPC3_SCSI_BC(0):
    case HPC3_SCSI_BC(1):
        {
            int channel = (addr - HPC3_SCSI_BC(0)) / 0x0100;
            val = s->scsi_dma[channel].bc;
            qemu_log_mask(LOG_UNIMP, "sgi_hpc3: read SCSI %d BC = 0x%08x\n", 
                         channel, (uint32_t)val);
        }
        break;
        
    case HPC3_SCSI_COUNT(0):
    case HPC3_SCSI_COUNT(1):
        {
            int channel = (addr - HPC3_SCSI_COUNT(0)) / 0x0100;
            val = s->scsi_dma[channel].count;
            qemu_log_mask(LOG_UNIMP, "sgi_hpc3: read SCSI %d count = 0x%08x\n", 
                         channel, (uint32_t)val);
        }
        break;
        
    case HPC3_SCSI_DMACFG(0):
    case HPC3_SCSI_DMACFG(1):
        {
            int channel = (addr - HPC3_SCSI_DMACFG(0)) / 0x0100;
            val = s->scsi_dma[channel].dmacfg;
            qemu_log_mask(LOG_UNIMP, "sgi_hpc3: read SCSI %d DMACFG = 0x%08x\n", 
                         channel, (uint32_t)val);
        }
        break;
        
    case HPC3_SCSI_PIOCFG(0):
    case HPC3_SCSI_PIOCFG(1):
        {
            int channel = (addr - HPC3_SCSI_PIOCFG(0)) / 0x0100;
            val = s->scsi_dma[channel].piocfg;
            qemu_log_mask(LOG_UNIMP, "sgi_hpc3: read SCSI %d PIOCFG = 0x%08x\n", 
                         channel, (uint32_t)val);
        }
        break;
        
    /* Ethernet registers */
    case HPC3_ENET_CONTROL:
        val = 0; /* Ethernet not active */
        qemu_log_mask(LOG_UNIMP, "sgi_hpc3: read ethernet control = 0x%08x\n", (uint32_t)val);
        break;
        
    case HPC3_ENET_MISC:
        val = s->enet.misc;
        qemu_log_mask(LOG_UNIMP, "sgi_hpc3: read ethernet misc = 0x%08x\n", (uint32_t)val);
        break;
        
    case HPC3_ENET_RX_FIFO:
        if (s->enet.rx_fifo_ptr > 0) {
            val = s->enet.rx_fifo[--s->enet.rx_fifo_ptr];
        }
        qemu_log_mask(LOG_UNIMP, "sgi_hpc3: read ethernet RX FIFO = 0x%08x\n", (uint32_t)val);
        break;
        
    /* Main control registers */
    case HPC3_INTSTAT:
        val = s->intstat;
        qemu_log_mask(LOG_UNIMP, "sgi_hpc3: read interrupt status = 0x%08x\n", (uint32_t)val);
        break;
        
    case HPC3_MISC:
        val = s->misc;
        qemu_log_mask(LOG_UNIMP, "sgi_hpc3: read misc control = 0x%08x\n", (uint32_t)val);
        break;
        
    case HPC3_CPU_AUX_CTRL:
        val = s->cpu_aux_ctrl;
        qemu_log_mask(LOG_UNIMP, "sgi_hpc3: read CPU aux control = 0x%08x\n", (uint32_t)val);
        break;
        
    /* PIO configuration registers */
    case HPC3_PIO_CONFIG_BASE ... (HPC3_PIO_CONFIG_BASE + 0x24):
        {
            int reg = (addr - HPC3_PIO_CONFIG_BASE) / 4;
            if (reg < 10) {
                val = s->pio_config[reg];
            }
            qemu_log_mask(LOG_UNIMP, "sgi_hpc3: read PIO config[%d] = 0x%08x\n", 
                         reg, (uint32_t)val);
        }
        break;
        
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "sgi_hpc3: bad read offset 0x%x\n", (int)addr);
        break;
    }
    
    return val;
}

static void sgi_hpc3_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    SGIHPC3State *s = SGI_HPC3(opaque);
    
    switch (addr) {
    /* PBUS DMA registers - handle all in one range */
    case HPC3_PBUS_CONTROL(0) ... HPC3_PBUS_DESCR(7):
        {
            int channel = (addr - HPC3_PBUS_CONTROL(0)) / 0x100;
            int reg_offset = (addr - HPC3_PBUS_CONTROL(0)) % 0x100;
            
            if (reg_offset == 0) {
                SGIHPC3PbusDma *dma = &s->pbus_dma[channel];
                dma->control = val;
                
                /* Start DMA if ACTIVE bit is set */
                if (val & HPC3_PBUS_CONTROL_ACTIVE) {
                    dma->active = true;
                    /* Simulate DMA completion after a short delay */
                    timer_mod(dma->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 
                             (NANOSECONDS_PER_SECOND / 1000)); /* 1ms */
                } else {
                    dma->active = false;
                    timer_del(dma->timer);
                }
                qemu_log_mask(LOG_UNIMP, "sgi_hpc3: write PBUS DMA %d control = 0x%08x\n", 
                             channel, (uint32_t)val);
            } else if (reg_offset == 4) {
                s->pbus_dma[channel].cur_ptr = val;
                qemu_log_mask(LOG_UNIMP, "sgi_hpc3: write PBUS DMA %d address = 0x%08x\n", 
                             channel, (uint32_t)val);
            } else if (reg_offset == 8) {
                s->pbus_dma[channel].desc_ptr = val;
                qemu_log_mask(LOG_UNIMP, "sgi_hpc3: write PBUS DMA %d descriptor = 0x%08x\n", 
                             channel, (uint32_t)val);
            }
        }
        break;
        
    /* SCSI DMA registers */
    case HPC3_SCSI_CONTROL(0):
    case HPC3_SCSI_CONTROL(1):
        {
            int channel = (addr - HPC3_SCSI_CONTROL(0)) / 0x0100;
            SGIHPC3ScsiDma *scsi = &s->scsi_dma[channel];
            
            scsi->ctrl = val;
            scsi->big_endian = !!(val & HPC3_SCSI_CTRL_ENDIAN);
            scsi->to_device = !!(val & HPC3_SCSI_CTRL_DIR);
            
            qemu_log_mask(LOG_UNIMP, "sgi_hpc3: write SCSI %d control = 0x%08x (endian=%d, dir=%d)\n", 
                         channel, (uint32_t)val, scsi->big_endian, scsi->to_device);
        }
        break;
        
    case HPC3_SCSI_CBP(0):
    case HPC3_SCSI_CBP(1):
        {
            int channel = (addr - HPC3_SCSI_CBP(0)) / 0x0100;
            s->scsi_dma[channel].cbp = val;
            qemu_log_mask(LOG_UNIMP, "sgi_hpc3: write SCSI %d CBP = 0x%08x\n", 
                         channel, (uint32_t)val);
        }
        break;
        
    case HPC3_SCSI_NBDP(0):
    case HPC3_SCSI_NBDP(1):
        {
            int channel = (addr - HPC3_SCSI_NBDP(0)) / 0x0100;
            s->scsi_dma[channel].nbdp = val;
            qemu_log_mask(LOG_UNIMP, "sgi_hpc3: write SCSI %d NBDP = 0x%08x\n", 
                         channel, (uint32_t)val);
        }
        break;
        
    case HPC3_SCSI_BC(0):
    case HPC3_SCSI_BC(1):
        {
            int channel = (addr - HPC3_SCSI_BC(0)) / 0x0100;
            s->scsi_dma[channel].bc = val;
            qemu_log_mask(LOG_UNIMP, "sgi_hpc3: write SCSI %d BC = 0x%08x\n", 
                         channel, (uint32_t)val);
        }
        break;
        
    case HPC3_SCSI_COUNT(0):
    case HPC3_SCSI_COUNT(1):
        {
            int channel = (addr - HPC3_SCSI_COUNT(0)) / 0x0100;
            s->scsi_dma[channel].count = val;
            qemu_log_mask(LOG_UNIMP, "sgi_hpc3: write SCSI %d count = 0x%08x\n", 
                         channel, (uint32_t)val);
        }
        break;
        
    case HPC3_SCSI_DMACFG(0):
    case HPC3_SCSI_DMACFG(1):
        {
            int channel = (addr - HPC3_SCSI_DMACFG(0)) / 0x0100;
            s->scsi_dma[channel].dmacfg = val;
            qemu_log_mask(LOG_UNIMP, "sgi_hpc3: write SCSI %d DMACFG = 0x%08x\n", 
                         channel, (uint32_t)val);
        }
        break;
        
    case HPC3_SCSI_PIOCFG(0):
    case HPC3_SCSI_PIOCFG(1):
        {
            int channel = (addr - HPC3_SCSI_PIOCFG(0)) / 0x0100;
            s->scsi_dma[channel].piocfg = val;
            qemu_log_mask(LOG_UNIMP, "sgi_hpc3: write SCSI %d PIOCFG = 0x%08x\n", 
                         channel, (uint32_t)val);
        }
        break;
        
    /* Ethernet registers */
    case HPC3_ENET_CONTROL:
        qemu_log_mask(LOG_UNIMP, "sgi_hpc3: write ethernet control = 0x%08x\n", (uint32_t)val);
        break;
        
    case HPC3_ENET_MISC:
        s->enet.misc = val;
        qemu_log_mask(LOG_UNIMP, "sgi_hpc3: write ethernet misc = 0x%08x\n", (uint32_t)val);
        break;
        
    case HPC3_ENET_TX_FIFO:
        if (s->enet.tx_fifo_ptr < sizeof(s->enet.tx_fifo)) {
            s->enet.tx_fifo[s->enet.tx_fifo_ptr++] = val;
        }
        qemu_log_mask(LOG_UNIMP, "sgi_hpc3: write ethernet TX FIFO = 0x%08x\n", (uint32_t)val);
        break;
        
    /* Main control registers */
    case HPC3_INTSTAT:
        /* Clear interrupt bits that are written with 1 */
        s->intstat &= ~val;
        sgi_hpc3_update_irq(s);
        qemu_log_mask(LOG_UNIMP, "sgi_hpc3: write interrupt status = 0x%08x (clear)\n", (uint32_t)val);
        break;
        
    case HPC3_MISC:
        s->misc = val;
        qemu_log_mask(LOG_UNIMP, "sgi_hpc3: write misc control = 0x%08x\n", (uint32_t)val);
        break;
        
    case HPC3_CPU_AUX_CTRL:
        s->cpu_aux_ctrl = val;
        qemu_log_mask(LOG_UNIMP, "sgi_hpc3: write CPU aux control = 0x%08x\n", (uint32_t)val);
        break;
        
    /* PIO configuration registers */
    case HPC3_PIO_CONFIG_BASE ... (HPC3_PIO_CONFIG_BASE + 0x24):
        {
            int reg = (addr - HPC3_PIO_CONFIG_BASE) / 4;
            if (reg < 10) {
                s->pio_config[reg] = val;
            }
            qemu_log_mask(LOG_UNIMP, "sgi_hpc3: write PIO config[%d] = 0x%08x\n", 
                         reg, (uint32_t)val);
        }
        break;
        
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "sgi_hpc3: bad write offset 0x%x = 0x%08x\n", 
                     (int)addr, (uint32_t)val);
        break;
    }
}

static const MemoryRegionOps sgi_hpc3_ops = {
    .read = sgi_hpc3_read,
    .write = sgi_hpc3_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void sgi_hpc3_reset(Object *obj, ResetType type)
{
    SGIHPC3State *s = SGI_HPC3(obj);
    int i;
    
    /* Reset main registers */
    s->intstat = 0;
    s->misc = 0;
    s->cpu_aux_ctrl = 0;
    
    /* Reset PBUS DMA channels */
    for (i = 0; i < 8; i++) {
        SGIHPC3PbusDma *dma = &s->pbus_dma[i];
        dma->active = false;
        dma->cur_ptr = 0;
        dma->desc_ptr = 0;
        dma->config = 0;
        dma->control = 0;
        timer_del(dma->timer);
    }
    
    /* Reset SCSI DMA channels */
    for (i = 0; i < 2; i++) {
        SGIHPC3ScsiDma *scsi = &s->scsi_dma[i];
        scsi->cbp = 0;
        scsi->nbdp = 0;
        scsi->ctrl = 0;
        scsi->bc = 0;
        scsi->count = 0;
        scsi->dmacfg = 0;
        scsi->piocfg = 0;
        scsi->drq = false;
        scsi->big_endian = false;
        scsi->to_device = false;
    }
    
    /* Reset ethernet state */
    s->enet.misc = 0;
    s->enet.rx_fifo_ptr = 0;
    s->enet.tx_fifo_ptr = 0;
    memset(s->enet.rx_fifo, 0, sizeof(s->enet.rx_fifo));
    memset(s->enet.tx_fifo, 0, sizeof(s->enet.tx_fifo));
    
    /* Reset PIO configuration */
    for (i = 0; i < 10; i++) {
        s->pio_config[i] = 0;
    }
}

static void sgi_hpc3_realize(DeviceState *dev, Error **errp)
{
    SGIHPC3State *s = SGI_HPC3(dev);
    int i;
    
    /* Initialize PBUS DMA timers */
    for (i = 0; i < 8; i++) {
        s->pbus_dma[i].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, 
                                           sgi_hpc3_pbus_dma_timer, 
                                           &s->pbus_dma[i]);
    }
}

static void sgi_hpc3_unrealize(DeviceState *dev)
{
    SGIHPC3State *s = SGI_HPC3(dev);
    int i;
    
    /* Clean up PBUS DMA timers */
    for (i = 0; i < 8; i++) {
        if (s->pbus_dma[i].timer) {
            timer_free(s->pbus_dma[i].timer);
            s->pbus_dma[i].timer = NULL;
        }
    }
}

static void sgi_hpc3_init(Object *obj)
{
    SGIHPC3State *s = SGI_HPC3(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    
    /* Initialize IRQ outputs */
    sysbus_init_irq(sbd, &s->scsi_irq[0]);        /* SCSI 0 interrupt */
    sysbus_init_irq(sbd, &s->scsi_irq[1]);        /* SCSI 1 interrupt */
    sysbus_init_irq(sbd, &s->enet_irq);           /* Ethernet interrupt */
    sysbus_init_irq(sbd, &s->dma_complete_irq);   /* DMA completion interrupt */
    
    /* Initialize memory region */
    memory_region_init_io(&s->iomem, obj, &sgi_hpc3_ops, s,
                          "sgi-hpc3", 0x80000);
    sysbus_init_mmio(sbd, &s->iomem);
}

static void sgi_hpc3_realize_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    
    dc->realize = sgi_hpc3_realize;
    dc->unrealize = sgi_hpc3_unrealize;
    rc->phases.hold = sgi_hpc3_reset;
    dc->desc = "SGI HPC3 High-performance Peripheral Controller";
}

static const TypeInfo sgi_hpc3_info = {
    .name = TYPE_SGI_HPC3,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SGIHPC3State),
    .instance_init = sgi_hpc3_init,
    .class_init = sgi_hpc3_realize_class_init,
};

static void sgi_hpc3_register_types(void)
{
    type_register_static(&sgi_hpc3_info);
}

type_init(sgi_hpc3_register_types)