/*
 * SGI IOC2 (I/O Controller 2) emulation
 *
 * The IOC2 provides system identification, GPIO, front panel controls,
 * and various system support functions for SGI IP30 systems.
 * 
 * Based on SGI IOC2 documentation and MAME implementation
 *
 * Copyright (c) 2025 [Author]
 * 
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/resettable.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_SGI_IOC2 "sgi-ioc2"
OBJECT_DECLARE_SIMPLE_TYPE(SGIIOC2State, SGI_IOC2)

/* IOC2 register offsets */
#define IOC2_PID                0x00    /* Product ID */
#define IOC2_SYSID              0x01    /* System ID */
#define IOC2_REVISION           0x02    /* Revision */
#define IOC2_RESET              0x03    /* Reset control */
#define IOC2_GPCR_S             0x04    /* General Purpose Control Set */
#define IOC2_GPCR_C             0x05    /* General Purpose Control Clear */
#define IOC2_PANEL              0x06    /* Panel register */
#define IOC2_FRONT_PANEL        0x07    /* Front panel control */
#define IOC2_STATUS             0x08    /* Status register */
#define IOC2_GFIO               0x09    /* General purpose FIFO I/O */
#define IOC2_GFCS               0x0A    /* General purpose FIFO control/status */
#define IOC2_GFCD               0x0B    /* General purpose FIFO control/data */
#define IOC2_GCSEL              0x0C    /* General purpose chip select */
#define IOC2_GFDI               0x0D    /* General purpose FIFO data input */
#define IOC2_GFDO               0x0E    /* General purpose FIFO data output */
#define IOC2_GPIO               0x0F    /* General purpose I/O */
#define IOC2_GPCR               0x10    /* General purpose control register */
#define IOC2_POWER              0x11    /* Power control */
#define IOC2_TEMP               0x12    /* Temperature sensor */
#define IOC2_FAN                0x13    /* Fan control */
#define IOC2_VOLTAGE            0x14    /* Voltage monitoring */
#define IOC2_LED                0x15    /* LED control */

/* IOC2 register bits and masks */
#define IOC2_GPCR_MUTE          0x01    /* Audio mute */
#define IOC2_GPCR_BEEP          0x02    /* Beeper control */
#define IOC2_GPCR_EISA_RESET    0x04    /* EISA reset */
#define IOC2_GPCR_UART2_RST     0x08    /* UART2 reset */
#define IOC2_GPCR_UART1_RST     0x10    /* UART1 reset */
#define IOC2_GPCR_PARALLEL_RST  0x20    /* Parallel port reset */
#define IOC2_GPCR_FLOPPY_RST    0x40    /* Floppy reset */
#define IOC2_GPCR_KBMS_RST      0x80    /* Keyboard/mouse reset */

#define IOC2_PANEL_POWER_STATE  0x01    /* Power button state */
#define IOC2_PANEL_POWER_IRQ    0x02    /* Power button interrupt */
#define IOC2_PANEL_VOLUME_UP    0x04    /* Volume up button */
#define IOC2_PANEL_VOLUME_DOWN  0x08    /* Volume down button */
#define IOC2_PANEL_RESET        0x10    /* Reset button */

#define IOC2_STATUS_POWER_OK    0x01    /* Power supply OK */
#define IOC2_STATUS_FAN_OK      0x02    /* Fan OK */
#define IOC2_STATUS_TEMP_OK     0x04    /* Temperature OK */
#define IOC2_STATUS_VOLTAGE_OK  0x08    /* Voltage OK */

/* GPIO pin definitions */
#define IOC2_GPIO_SCSI_LED      0x01    /* SCSI activity LED */
#define IOC2_GPIO_ENET_LED      0x02    /* Ethernet activity LED */
#define IOC2_GPIO_AUDIO_MUTE    0x04    /* Audio mute */
#define IOC2_GPIO_POWER_LED     0x08    /* Power LED */

struct SGIIOC2State {
    SysBusDevice parent_obj;
    
    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq power_irq;      /* Power button interrupt */
    qemu_irq panel_irq;      /* Front panel interrupt */
    
    /* IOC2 identification registers */
    uint8_t pid;             /* Product ID */
    uint8_t sysid;           /* System ID */
    uint8_t revision;        /* Revision */
    uint8_t reset;           /* Reset control */
    
    /* General purpose control */
    uint8_t gpcr_s;          /* GP control set */
    uint8_t gpcr_c;          /* GP control clear */
    uint8_t gpcr;            /* GP control register */
    
    /* Panel and front panel */
    uint8_t panel;           /* Panel register */
    uint8_t front_panel;     /* Front panel control */
    uint8_t status;          /* Status register */
    
    /* GPIO and FIFO */
    uint8_t gfio;            /* GP FIFO I/O */
    uint8_t gfcs;            /* GP FIFO control/status */
    uint8_t gfcd;            /* GP FIFO control/data */
    uint8_t gcsel;           /* GP chip select */
    uint8_t gfdi;            /* GP FIFO data input */
    uint8_t gfdo;            /* GP FIFO data output */
    uint8_t gpio;            /* General purpose I/O */
    
    /* System monitoring */
    uint8_t power;           /* Power control */
    uint8_t temp;            /* Temperature sensor */
    uint8_t fan;             /* Fan control */
    uint8_t voltage;         /* Voltage monitoring */
    uint8_t led;             /* LED control */
    
    /* Internal state */
    bool power_button_pressed;
    bool reset_button_pressed;
    QEMUTimer *panel_timer;  /* For debouncing panel buttons */
    
    /* FIFO state */
    uint8_t fifo_data[256];
    int fifo_read_ptr;
    int fifo_write_ptr;
    int fifo_count;
};

static void sgi_ioc2_update_irq(SGIIOC2State *s)
{
    /* Update power button interrupt */
    qemu_set_irq(s->power_irq, !!(s->panel & IOC2_PANEL_POWER_IRQ));
    
    /* Update general panel interrupt */
    qemu_set_irq(s->panel_irq, !!(s->front_panel & 0x80)); /* Interrupt pending bit */
}

static void sgi_ioc2_panel_timer(void *opaque)
{
    SGIIOC2State *s = (SGIIOC2State *)opaque;
    
    /* Handle button debouncing and state changes */
    if (s->power_button_pressed) {
        s->panel |= IOC2_PANEL_POWER_IRQ;
        s->power_button_pressed = false;
        sgi_ioc2_update_irq(s);
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: power button interrupt generated\n");
    }
    
    if (s->reset_button_pressed) {
        s->panel |= IOC2_PANEL_RESET;
        s->reset_button_pressed = false;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: reset button pressed\n");
    }
}

static uint64_t sgi_ioc2_read(void *opaque, hwaddr addr, unsigned size)
{
    SGIIOC2State *s = SGI_IOC2(opaque);
    uint64_t val = 0;
    
    switch (addr) {
    case IOC2_PID:
        val = s->pid;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read PID = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_SYSID:
        val = s->sysid;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read SYSID = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_REVISION:
        val = s->revision;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read REVISION = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_RESET:
        val = s->reset;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read RESET = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_GPCR_S:
        val = s->gpcr_s;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read GPCR_S = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_GPCR_C:
        val = s->gpcr_c;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read GPCR_C = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_PANEL:
        val = s->panel;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read PANEL = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_FRONT_PANEL:
        val = s->front_panel;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read FRONT_PANEL = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_STATUS:
        /* Return system status - all OK for now */
        val = s->status | IOC2_STATUS_POWER_OK | IOC2_STATUS_FAN_OK | 
              IOC2_STATUS_TEMP_OK | IOC2_STATUS_VOLTAGE_OK;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read STATUS = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_GFIO:
        val = s->gfio;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read GFIO = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_GFCS:
        val = s->gfcs;
        /* Add FIFO status bits */
        if (s->fifo_count == 0) {
            val |= 0x01; /* FIFO empty */
        }
        if (s->fifo_count >= 128) {
            val |= 0x02; /* FIFO full */
        }
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read GFCS = 0x%02x (fifo_count=%d)\n", 
                     (uint8_t)val, s->fifo_count);
        break;
        
    case IOC2_GFCD:
        val = s->gfcd;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read GFCD = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_GCSEL:
        val = s->gcsel;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read GCSEL = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_GFDI:
        /* Read from FIFO */
        if (s->fifo_count > 0) {
            val = s->fifo_data[s->fifo_read_ptr];
            s->fifo_read_ptr = (s->fifo_read_ptr + 1) % 256;
            s->fifo_count--;
        } else {
            val = s->gfdi;
        }
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read GFDI = 0x%02x (fifo_count=%d)\n", 
                     (uint8_t)val, s->fifo_count);
        break;
        
    case IOC2_GFDO:
        val = s->gfdo;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read GFDO = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_GPIO:
        val = s->gpio;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read GPIO = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_GPCR:
        val = s->gpcr;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read GPCR = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_POWER:
        val = s->power;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read POWER = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_TEMP:
        /* Return normal temperature (~25°C) */
        val = 0x19;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read TEMP = 0x%02x (25°C)\n", (uint8_t)val);
        break;
        
    case IOC2_FAN:
        val = s->fan;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read FAN = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_VOLTAGE:
        /* Return normal voltage levels */
        val = 0x55; /* All voltage rails OK */
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read VOLTAGE = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_LED:
        val = s->led;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: read LED = 0x%02x\n", (uint8_t)val);
        break;
        
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "sgi_ioc2: invalid read at 0x%" HWADDR_PRIx "\n", addr);
        break;
    }
    
    return val;
}

static void sgi_ioc2_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    SGIIOC2State *s = SGI_IOC2(opaque);
    
    switch (addr) {
    case IOC2_RESET:
        s->reset = val;
        if (val & 0x01) {
            qemu_log_mask(LOG_UNIMP, "sgi_ioc2: system reset requested\n");
            /* Could trigger system reset here */
        }
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: write RESET = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_GPCR_S:
        /* Set bits in general purpose control register */
        s->gpcr |= val;
        s->gpcr_s = val;
        
        if (val & IOC2_GPCR_MUTE) {
            qemu_log_mask(LOG_UNIMP, "sgi_ioc2: audio mute enabled\n");
        }
        if (val & IOC2_GPCR_BEEP) {
            qemu_log_mask(LOG_UNIMP, "sgi_ioc2: beeper activated\n");
        }
        if (val & IOC2_GPCR_EISA_RESET) {
            qemu_log_mask(LOG_UNIMP, "sgi_ioc2: EISA reset asserted\n");
        }
        
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: write GPCR_S = 0x%02x (GPCR now 0x%02x)\n", 
                     (uint8_t)val, s->gpcr);
        break;
        
    case IOC2_GPCR_C:
        /* Clear bits in general purpose control register */
        s->gpcr &= ~val;
        s->gpcr_c = val;
        
        if (val & IOC2_GPCR_MUTE) {
            qemu_log_mask(LOG_UNIMP, "sgi_ioc2: audio mute disabled\n");
        }
        if (val & IOC2_GPCR_EISA_RESET) {
            qemu_log_mask(LOG_UNIMP, "sgi_ioc2: EISA reset released\n");
        }
        
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: write GPCR_C = 0x%02x (GPCR now 0x%02x)\n", 
                     (uint8_t)val, s->gpcr);
        break;
        
    case IOC2_PANEL:
        /* Clear interrupt bits that are written with 1 */
        s->panel &= ~(val & (IOC2_PANEL_POWER_IRQ | IOC2_PANEL_RESET));
        s->panel = (s->panel & 0xF0) | (val & 0x0F);
        sgi_ioc2_update_irq(s);
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: write PANEL = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_FRONT_PANEL:
        s->front_panel = val;
        
        /* Simulate front panel button presses */
        if (val & IOC2_PANEL_VOLUME_UP) {
            qemu_log_mask(LOG_UNIMP, "sgi_ioc2: volume up button pressed\n");
        }
        if (val & IOC2_PANEL_VOLUME_DOWN) {
            qemu_log_mask(LOG_UNIMP, "sgi_ioc2: volume down button pressed\n");
        }
        
        sgi_ioc2_update_irq(s);
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: write FRONT_PANEL = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_STATUS:
        s->status = val;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: write STATUS = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_GFIO:
        s->gfio = val;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: write GFIO = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_GFCS:
        s->gfcs = val;
        
        /* Handle FIFO control operations */
        if (val & 0x80) { /* FIFO reset */
            s->fifo_read_ptr = 0;
            s->fifo_write_ptr = 0;
            s->fifo_count = 0;
            qemu_log_mask(LOG_UNIMP, "sgi_ioc2: FIFO reset\n");
        }
        
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: write GFCS = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_GFCD:
        s->gfcd = val;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: write GFCD = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_GCSEL:
        s->gcsel = val;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: write GCSEL = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_GFDI:
        s->gfdi = val;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: write GFDI = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_GFDO:
        /* Write to FIFO */
        if (s->fifo_count < 256) {
            s->fifo_data[s->fifo_write_ptr] = val;
            s->fifo_write_ptr = (s->fifo_write_ptr + 1) % 256;
            s->fifo_count++;
        }
        s->gfdo = val;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: write GFDO = 0x%02x (fifo_count=%d)\n", 
                     (uint8_t)val, s->fifo_count);
        break;
        
    case IOC2_GPIO:
        s->gpio = val;
        
        /* Handle GPIO operations */
        if (val & IOC2_GPIO_SCSI_LED) {
            qemu_log_mask(LOG_UNIMP, "sgi_ioc2: SCSI LED on\n");
        }
        if (val & IOC2_GPIO_ENET_LED) {
            qemu_log_mask(LOG_UNIMP, "sgi_ioc2: Ethernet LED on\n");
        }
        if (val & IOC2_GPIO_AUDIO_MUTE) {
            qemu_log_mask(LOG_UNIMP, "sgi_ioc2: audio mute via GPIO\n");
        }
        if (val & IOC2_GPIO_POWER_LED) {
            qemu_log_mask(LOG_UNIMP, "sgi_ioc2: power LED on\n");
        }
        
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: write GPIO = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_GPCR:
        s->gpcr = val;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: write GPCR = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_POWER:
        s->power = val;
        
        if (val & 0x01) {
            qemu_log_mask(LOG_UNIMP, "sgi_ioc2: system power down requested\n");
        }
        if (val & 0x02) {
            qemu_log_mask(LOG_UNIMP, "sgi_ioc2: power button interrupt enable\n");
        }
        
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: write POWER = 0x%02x\n", (uint8_t)val);
        break;
        
    case IOC2_FAN:
        s->fan = val;
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: write FAN = 0x%02x (fan speed control)\n", (uint8_t)val);
        break;
        
    case IOC2_LED:
        s->led = val;
        
        /* Control various system LEDs */
        qemu_log_mask(LOG_UNIMP, "sgi_ioc2: write LED = 0x%02x (LED control)\n", (uint8_t)val);
        break;
        
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "sgi_ioc2: invalid write at 0x%" HWADDR_PRIx " = 0x%" PRIx64 "\n", addr, val);
        break;
    }
}

static const MemoryRegionOps sgi_ioc2_ops = {
    .read = sgi_ioc2_read,
    .write = sgi_ioc2_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 1,
    },
};

static void sgi_ioc2_realize(DeviceState *dev, Error **errp)
{
    SGIIOC2State *s = SGI_IOC2(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    
    memory_region_init_io(&s->iomem, OBJECT(s), &sgi_ioc2_ops, s,
                          "sgi-ioc2", 0x10000);
    sysbus_init_mmio(sbd, &s->iomem);
    
    /* Initialize IRQ outputs */
    sysbus_init_irq(sbd, &s->irq);
    sysbus_init_irq(sbd, &s->power_irq);
    sysbus_init_irq(sbd, &s->panel_irq);
    
    /* Initialize panel timer */
    s->panel_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sgi_ioc2_panel_timer, s);
}

static void sgi_ioc2_unrealize(DeviceState *dev)
{
    SGIIOC2State *s = SGI_IOC2(dev);
    
    if (s->panel_timer) {
        timer_free(s->panel_timer);
        s->panel_timer = NULL;
    }
}

static void sgi_ioc2_reset(Object *obj, ResetType type)
{
    SGIIOC2State *s = SGI_IOC2(obj);
    
    /* Initialize IOC2 identification registers */
    s->pid = 0x09;      /* IOC2 product ID */
    s->sysid = 0x01;    /* System ID - IP30 */
    s->revision = 0x01; /* Revision 1 */
    s->reset = 0x00;
    
    /* Initialize control registers */
    s->gpcr_s = 0x00;
    s->gpcr_c = 0x00;
    s->gpcr = 0x00;
    
    /* Initialize panel registers */
    s->panel = IOC2_PANEL_POWER_STATE;  /* Power button not pressed */
    s->front_panel = 0x00;
    s->status = 0x00;
    
    /* Initialize GPIO and FIFO registers */
    s->gfio = 0x00;
    s->gfcs = 0x01;     /* FIFO empty */
    s->gfcd = 0x00;
    s->gcsel = 0x00;
    s->gfdi = 0x00;
    s->gfdo = 0x00;
    s->gpio = 0x00;
    
    /* Initialize system monitoring registers */
    s->power = 0x00;
    s->temp = 0x19;     /* ~25°C */
    s->fan = 0xFF;      /* Fan at full speed */
    s->voltage = 0x55;  /* All voltage rails OK */
    s->led = 0x00;
    
    /* Initialize internal state */
    s->power_button_pressed = false;
    s->reset_button_pressed = false;
    
    /* Initialize FIFO state */
    s->fifo_read_ptr = 0;
    s->fifo_write_ptr = 0;
    s->fifo_count = 0;
    memset(s->fifo_data, 0, sizeof(s->fifo_data));
    
    /* Cancel timer */
    if (s->panel_timer) {
        timer_del(s->panel_timer);
    }
}

static void sgi_ioc2_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    
    dc->realize = sgi_ioc2_realize;
    dc->unrealize = sgi_ioc2_unrealize;
    rc->phases.hold = sgi_ioc2_reset;
    dc->desc = "SGI IOC2 I/O Controller with GPIO, front panel, and system monitoring";
}

static const TypeInfo sgi_ioc2_info = {
    .name = TYPE_SGI_IOC2,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SGIIOC2State),
    .class_init = sgi_ioc2_class_init,
};

static void sgi_ioc2_register_types(void)
{
    type_register_static(&sgi_ioc2_info);
}

type_init(sgi_ioc2_register_types)