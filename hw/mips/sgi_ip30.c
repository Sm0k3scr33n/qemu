/*
 * SGI IP30 (Octane/Tezro) Machine
 *
 * Based on MAME's SGI implementation and adapted for QEMU architecture
 * 
 * This file implements the SGI Octane/Tezro workstation machine type for QEMU.
 * The IP30 architecture features:
 * - R10000/R12000/R14000/R16000 MIPS CPU
 * - CRIME (Compression Realtime Information Manager Engine) chipset
 * - MACE (Multimedia, Audio, Communications Engine) I/O
 * - HPC3 (High Performance Channel 3) peripheral controller
 * - Various SGI-specific devices
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/boards.h"
#include "hw/mips/mips.h"
#include "hw/qdev-properties.h"
#include "cpu.h"
#include "hw/char/serial.h"
#include "hw/misc/sgi_hpc3.h"
#include "hw/misc/sgi_ioc2.h"
#include "hw/misc/sgi_mc.h"
#include "hw/display/sgi_graphics.h"
#include "hw/loader.h"
#include "hw/sysbus.h"
#include "system/reset.h"
#include "system/runstate.h"
#include "qemu/units.h"
#include "qemu/error-report.h"

#define TYPE_SGI_IP30_MACHINE MACHINE_TYPE_NAME("sgi-ip30")
OBJECT_DECLARE_SIMPLE_TYPE(SGIIP30MachineState, SGI_IP30_MACHINE)

/* SGI IP30 Memory Layout (based on MAME and SGI documentation) */
#define SGI_IP30_RAM_BASE       0x00000000ULL
#define SGI_IP30_RAM_SIZE       (2 * GiB)  /* Standard configuration */

/* Device Memory Addresses */
#define SGI_IP30_CRIME_BASE     0x14000000ULL
#define SGI_IP30_CRIME_SIZE     0x1000000ULL

#define SGI_IP30_MACE_BASE      0x1f000000ULL  
#define SGI_IP30_MACE_SIZE      0x1000000ULL

#define SGI_IP30_SYSCTL_BASE    0x1f000000ULL  /* IP30 system controller */
#define SGI_IP30_SYSCTL_SIZE    0x100ULL

#define SGI_IP30_HPC3_BASE      0x1fb80000ULL
#define SGI_IP30_HPC3_SIZE      0x80000ULL

#define SGI_IP30_IOC2_BASE      0x1fbd0000ULL
#define SGI_IP30_IOC2_SIZE      0x10000ULL

/* Graphics/Frame Buffer */
#define SGI_IP30_GFX_BASE       0x1c000000ULL
#define SGI_IP30_GFX_SIZE       0x1000000ULL

/* PROM/BIOS */
#define SGI_IP30_PROM_BASE      0x1fc00000ULL
#define SGI_IP30_PROM_SIZE      0x400000ULL

struct SGIIP30MachineState {
    MachineState parent_obj;
    
    /* Key system components */
    DeviceState *crime;      /* CRIME chipset */
    DeviceState *mace;       /* MACE I/O controller */  
    DeviceState *hpc3;       /* HPC3 peripheral controller */
    DeviceState *ioc2;       /* IOC2 I/O controller */
    DeviceState *mc;         /* Memory controller */
    DeviceState *graphics;   /* Graphics subsystem */
    DeviceState *sysctl;     /* IP30 system controller */
};

/* Initialize SGI IP30 system devices */
static void sgi_ip30_init_devices(SGIIP30MachineState *sms, MemoryRegion *system_memory,
                                  unsigned int cpu_count)
{
    /* Create IP30 system controller - must be first for CPU detection */
    sms->sysctl = qdev_new("sgi-ip30-sysctl");
    qdev_prop_set_uint32(sms->sysctl, "cpu-count", cpu_count);
    qdev_prop_set_uint32(sms->sysctl, "cpu-type", 0x01); /* R10000 family */
    sysbus_realize_and_unref(SYS_BUS_DEVICE(sms->sysctl), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(sms->sysctl), 0, SGI_IP30_SYSCTL_BASE);
    
    /* Create CRIME chipset - it handles system interrupts */
    sms->crime = qdev_new("sgi-crime");
    sysbus_realize_and_unref(SYS_BUS_DEVICE(sms->crime), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(sms->crime), 0, SGI_IP30_CRIME_BASE);    /* Create MACE I/O controller */
    sms->mace = qdev_new("sgi-mace");
    sysbus_realize_and_unref(SYS_BUS_DEVICE(sms->mace), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(sms->mace), 0, SGI_IP30_MACE_BASE);
    
    /* Connect MACE interrupts to CRIME */
    for (int i = 0; i < 4; i++) {
        qemu_irq mace_irq = qdev_get_gpio_in_named(sms->crime, "mace", i);
        sysbus_connect_irq(SYS_BUS_DEVICE(sms->mace), i, mace_irq);
    }
    
    /* Create HPC3 peripheral controller */
    sms->hpc3 = qdev_new(TYPE_SGI_HPC3);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(sms->hpc3), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(sms->hpc3), 0, SGI_IP30_HPC3_BASE);
    
    /* Connect HPC3 SCSI interrupts to CRIME */
    qemu_irq scsi0_irq = qdev_get_gpio_in_named(sms->crime, "scsi", 0);
    qemu_irq scsi1_irq = qdev_get_gpio_in_named(sms->crime, "scsi", 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(sms->hpc3), 0, scsi0_irq);
    sysbus_connect_irq(SYS_BUS_DEVICE(sms->hpc3), 1, scsi1_irq);
    
    /* Connect HPC3 ethernet interrupt to CRIME */
    qemu_irq ethernet_irq = qdev_get_gpio_in_named(sms->crime, "ethernet", 0);
    sysbus_connect_irq(SYS_BUS_DEVICE(sms->hpc3), 2, ethernet_irq);
    
    /* Create IOC2 I/O controller */  
    sms->ioc2 = qdev_new("sgi-ioc2");
    sysbus_realize_and_unref(SYS_BUS_DEVICE(sms->ioc2), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(sms->ioc2), 0, SGI_IP30_IOC2_BASE);
    
    /* Create Memory Controller */
    sms->mc = qdev_new("sgi-mc");
    sysbus_realize_and_unref(SYS_BUS_DEVICE(sms->mc), &error_fatal);
    
    /* Create Graphics subsystem */
    sms->graphics = qdev_new("sgi-graphics");
    sysbus_realize_and_unref(SYS_BUS_DEVICE(sms->graphics), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(sms->graphics), 0, SGI_IP30_GFX_BASE);
}

/* Main SGI IP30 machine initialization */
static void sgi_ip30_machine_init(MachineState *machine)
{
    SGIIP30MachineState *sms = SGI_IP30_MACHINE(machine);
    MemoryRegion *system_memory = get_system_memory();
    MemoryRegion *prom_region;
    MIPSCPU *cpu;
    CPUMIPSState *env;
    int i;
    
    /* Validate memory size */
    if (machine->ram_size > SGI_IP30_RAM_SIZE) {
        error_report("SGI IP30 machine supports up to %u MB of RAM",
                     (unsigned)(SGI_IP30_RAM_SIZE / MiB));
        exit(1);
    }
    
    /* Validate CPU count (Tezro supports 1-4 CPUs) */
    if (machine->smp.cpus < 1 || machine->smp.cpus > 4) {
        error_report("SGI IP30 Tezro supports 1-4 CPUs (requested: %u)", 
                     machine->smp.cpus);
        exit(1);
    }
    
    /* Create CPU - default to R14000 if not specified */
    if (!machine->cpu_type) {
        machine->cpu_type = "R14000-" TYPE_MIPS_CPU;
    }
    
    /* Set up memory regions */
    memory_region_add_subregion(system_memory, SGI_IP30_RAM_BASE, machine->ram);
    
    /* Create PROM region */
    prom_region = g_new(MemoryRegion, 1);
    memory_region_init_rom(prom_region, NULL, "sgi-ip30.prom",
                           SGI_IP30_PROM_SIZE, &error_fatal);
    memory_region_add_subregion(system_memory, SGI_IP30_PROM_BASE, prom_region);
    
    /* Initialize system devices */
    sgi_ip30_init_devices(sms, system_memory, machine->smp.cpus);
    
    /* Create all requested CPUs (Tezro SMP configuration) */
    for (i = 0; i < machine->smp.cpus; i++) {
        cpu = mips_cpu_create_with_clock(machine->cpu_type, NULL, false);
        env = &cpu->env;
        
        /* Set CPU ID for SMP identification */
        env->CP0_EBase = i;  /* CPU number in multiprocessor system */
        
        /* Connect CRIME interrupt to this CPU */
        qemu_irq cpu_irq = qdev_get_gpio_in(DEVICE(cpu), 2); /* IP2 interrupt line */
        sysbus_connect_irq(SYS_BUS_DEVICE(sms->crime), i, cpu_irq);
        
        /* Set reset vector for MIPS CPU */
        env->active_tc.PC = SGI_IP30_PROM_BASE;
        
        /* For secondary CPUs (CPU 1-3), start in wait state */
        /* PROM will wake them up during SMP initialization */
        if (i > 0) {
            env->active_tc.PC = SGI_IP30_PROM_BASE + 0x1000; /* Secondary entry point */
        }
    }
    
    /* Load PROM/BIOS if provided */
    if (machine->firmware) {
        int64_t prom_size = load_image_targphys(machine->firmware,
                                                SGI_IP30_PROM_BASE,
                                                SGI_IP30_PROM_SIZE);
        if (prom_size < 0) {
            error_report("Could not load SGI IP30 PROM '%s'", machine->firmware);
            exit(1);
        }
    }
}

/* SGI IP30 machine class initialization */
static void sgi_ip30_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    
    mc->desc = "SGI IP30 (Octane/Tezro) Workstation";
    mc->init = sgi_ip30_machine_init;
    mc->max_cpus = 4;  /* Tezro supports up to 4 CPUs in SMP configuration */
    mc->default_cpu_type = "R14000-" TYPE_MIPS_CPU;
    mc->default_ram_size = 512 * MiB;  /* Standard configuration */
    mc->default_ram_id = "sgi-ip30.ram";
    
    /* Supported CPU types for IP30 */
    mc->valid_cpu_types = (const char *[]) {
        "R10000-" TYPE_MIPS_CPU,
        "R12000-" TYPE_MIPS_CPU, 
        "R14000-" TYPE_MIPS_CPU,
        "R16000-" TYPE_MIPS_CPU,
        NULL
    };
}

/* SGI IP30 machine type registration */
static const TypeInfo sgi_ip30_machine_info = {
    .name = TYPE_SGI_IP30_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(SGIIP30MachineState),
    .class_init = sgi_ip30_machine_class_init,
};

static void sgi_ip30_machine_type_init(void)
{
    type_register_static(&sgi_ip30_machine_info);
}

type_init(sgi_ip30_machine_type_init)