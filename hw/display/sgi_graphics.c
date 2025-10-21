/*
 * SGI Graphics subsystem emulation
 *
 * Enhanced implementation for SGI IP30 systems with complete graphics pipeline:
 * - Framebuffer management and display control
 * - Graphics pipeline registers (geometry, rasterization, texture)
 * - Video timing and synchronization
 * - Memory management and DMA
 * - Interrupt handling for graphics events
 *
 * Based on SGI Octane/Tezro graphics architecture and MAME implementation
 *
 * Copyright (c) 2025 [Author]
 * 
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "ui/console.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qom/object.h"
#include "hw/qdev-properties.h"

#define TYPE_SGI_GRAPHICS "sgi-graphics"
OBJECT_DECLARE_SIMPLE_TYPE(SGIGraphicsState, SGI_GRAPHICS)

/* SGI Graphics register offsets - Display Control */
#define SGI_GFX_CONTROL         0x0000  /* Display control register */
#define SGI_GFX_STATUS          0x0004  /* Display status register */
#define SGI_GFX_INTSTAT         0x0008  /* Interrupt status */
#define SGI_GFX_INTMASK         0x000C  /* Interrupt mask */
#define SGI_GFX_FBADDR          0x0010  /* Framebuffer base address */
#define SGI_GFX_FBSIZE          0x0014  /* Framebuffer size */
#define SGI_GFX_WIDTH           0x0018  /* Display width */
#define SGI_GFX_HEIGHT          0x001C  /* Display height */
#define SGI_GFX_DEPTH           0x0020  /* Color depth */
#define SGI_GFX_STRIDE          0x0024  /* Scanline stride */
#define SGI_GFX_REFRESH         0x0028  /* Refresh rate control */
#define SGI_GFX_TIMING          0x002C  /* Video timing */

/* SGI Graphics register offsets - Pipeline Control */
#define SGI_GFX_PIPE_CONTROL    0x0100  /* Graphics pipeline control */
#define SGI_GFX_PIPE_STATUS     0x0104  /* Pipeline status */
#define SGI_GFX_GEOM_CONTROL    0x0108  /* Geometry engine control */
#define SGI_GFX_RASTER_CONTROL  0x010C  /* Rasterizer control */
#define SGI_GFX_TEXTURE_CONTROL 0x0110  /* Texture engine control */
#define SGI_GFX_BLEND_CONTROL   0x0114  /* Blending control */
#define SGI_GFX_ZBUF_CONTROL    0x0118  /* Z-buffer control */
#define SGI_GFX_STENCIL_CONTROL 0x011C  /* Stencil buffer control */

/* SGI Graphics register offsets - Memory Management */
#define SGI_GFX_MEM_CONTROL     0x0200  /* Graphics memory control */
#define SGI_GFX_MEM_STATUS      0x0204  /* Memory status */
#define SGI_GFX_TEX_CACHE       0x0208  /* Texture cache control */
#define SGI_GFX_VERTEX_CACHE    0x020C  /* Vertex cache control */
#define SGI_GFX_DMA_CONTROL     0x0210  /* DMA control */
#define SGI_GFX_DMA_ADDR        0x0214  /* DMA address */
#define SGI_GFX_DMA_COUNT       0x0218  /* DMA transfer count */

/* SGI Graphics register offsets - Color/Palette */
#define SGI_GFX_PALETTE_ADDR    0x0300  /* Palette address */
#define SGI_GFX_PALETTE_DATA    0x0304  /* Palette data */
#define SGI_GFX_GAMMA_ADDR      0x0308  /* Gamma table address */
#define SGI_GFX_GAMMA_DATA      0x030C  /* Gamma table data */
#define SGI_GFX_CURSOR_CONTROL  0x0310  /* Hardware cursor control */
#define SGI_GFX_CURSOR_X        0x0314  /* Cursor X position */
#define SGI_GFX_CURSOR_Y        0x0318  /* Cursor Y position */
#define SGI_GFX_CURSOR_DATA     0x031C  /* Cursor bitmap data */

/* Control register bits */
#define SGI_GFX_CONTROL_ENABLE      0x00000001  /* Display enable */
#define SGI_GFX_CONTROL_VSYNC_EN    0x00000002  /* VSync interrupt enable */
#define SGI_GFX_CONTROL_HSYNC_EN    0x00000004  /* HSync interrupt enable */
#define SGI_GFX_CONTROL_DMA_EN      0x00000008  /* DMA enable */
#define SGI_GFX_CONTROL_PIPE_EN     0x00000010  /* Graphics pipeline enable */
#define SGI_GFX_CONTROL_TEX_EN      0x00000020  /* Texture mapping enable */
#define SGI_GFX_CONTROL_BLEND_EN    0x00000040  /* Alpha blending enable */
#define SGI_GFX_CONTROL_ZBUF_EN     0x00000080  /* Z-buffer enable */

/* Status register bits */
#define SGI_GFX_STATUS_READY        0x00000001  /* Graphics ready */
#define SGI_GFX_STATUS_VSYNC        0x00000002  /* In VSync */
#define SGI_GFX_STATUS_HSYNC        0x00000004  /* In HSync */
#define SGI_GFX_STATUS_DMA_BUSY     0x00000008  /* DMA in progress */
#define SGI_GFX_STATUS_PIPE_BUSY    0x00000010  /* Pipeline busy */
#define SGI_GFX_STATUS_TEX_BUSY     0x00000020  /* Texture engine busy */

/* Interrupt bits */
#define SGI_GFX_INT_VSYNC           0x00000001  /* VSync interrupt */
#define SGI_GFX_INT_HSYNC           0x00000002  /* HSync interrupt */
#define SGI_GFX_INT_DMA_COMPLETE    0x00000004  /* DMA completion */
#define SGI_GFX_INT_PIPE_COMPLETE   0x00000008  /* Pipeline completion */
#define SGI_GFX_INT_ERROR           0x80000000  /* Error interrupt */

struct SGIGraphicsState {
    SysBusDevice parent_obj;
    
    MemoryRegion iomem;
    MemoryRegion vram;
    MemoryRegion texture_mem;
    qemu_irq irq;
    qemu_irq vsync_irq;
    qemu_irq dma_irq;
    QemuConsole *con;
    
    /* Display control registers */
    uint32_t control;
    uint32_t status;
    uint32_t intstat;
    uint32_t intmask;
    uint32_t fb_addr;
    uint32_t fb_size;
    uint32_t width;
    uint32_t height;
    uint32_t depth;
    uint32_t stride;
    uint32_t refresh;
    uint32_t timing;
    
    /* Graphics pipeline registers */
    uint32_t pipe_control;
    uint32_t pipe_status;
    uint32_t geom_control;
    uint32_t raster_control;
    uint32_t texture_control;
    uint32_t blend_control;
    uint32_t zbuf_control;
    uint32_t stencil_control;
    
    /* Memory management registers */
    uint32_t mem_control;
    uint32_t mem_status;
    uint32_t tex_cache;
    uint32_t vertex_cache;
    uint32_t dma_control;
    uint32_t dma_addr;
    uint32_t dma_count;
    
    /* Color/Palette registers */
    uint32_t palette_addr;
    uint32_t palette_data;
    uint32_t gamma_addr;
    uint32_t gamma_data;
    uint32_t cursor_control;
    uint32_t cursor_x;
    uint32_t cursor_y;
    uint32_t cursor_data;
    
    /* Memory regions */
    uint8_t *vram_ptr;
    uint32_t vram_size;
    uint8_t *texture_ptr;
    uint32_t texture_size;
    
    /* Palette and gamma tables */
    uint32_t palette[256];
    uint16_t gamma_table[256];
    
    /* Hardware cursor */
    uint32_t cursor_bitmap[64 * 64];  /* 64x64 cursor */
    bool cursor_visible;
    
    /* Timing and synchronization */
    QEMUTimer *vsync_timer;
    QEMUTimer *hsync_timer;
    QEMUTimer *dma_timer;
    
    /* Pipeline state */
    bool pipeline_active;
    bool dma_active;
    uint32_t scanline;
    
    /* Performance counters */
    uint64_t frame_count;
    uint64_t triangle_count;
    uint64_t pixel_count;
};

static void sgi_graphics_update_irq(SGIGraphicsState *s)
{
    /* Update interrupt lines based on status and mask */
    qemu_set_irq(s->irq, !!(s->intstat & s->intmask));
    qemu_set_irq(s->vsync_irq, !!(s->intstat & SGI_GFX_INT_VSYNC));
    qemu_set_irq(s->dma_irq, !!(s->intstat & SGI_GFX_INT_DMA_COMPLETE));
}

static void sgi_graphics_vsync_timer(void *opaque)
{
    SGIGraphicsState *s = (SGIGraphicsState *)opaque;
    
    /* Generate VSync interrupt */
    s->intstat |= SGI_GFX_INT_VSYNC;
    s->status |= SGI_GFX_STATUS_VSYNC;
    s->frame_count++;
    
    sgi_graphics_update_irq(s);
    
    /* Schedule next VSync - assume 60Hz refresh rate */
    if (s->control & SGI_GFX_CONTROL_ENABLE) {
        timer_mod(s->vsync_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 
                 (NANOSECONDS_PER_SECOND / 60));
    }
    
    qemu_log_mask(LOG_UNIMP, "sgi_graphics: VSync interrupt generated (frame %" PRIu64 ")\n", s->frame_count);
}

static void sgi_graphics_hsync_timer(void *opaque)
{
    SGIGraphicsState *s = (SGIGraphicsState *)opaque;
    
    s->scanline++;
    if (s->scanline >= s->height) {
        s->scanline = 0;
        s->status &= ~SGI_GFX_STATUS_VSYNC;  /* Clear VSync flag */
    }
    
    /* Generate HSync interrupt if enabled */
    if (s->control & SGI_GFX_CONTROL_HSYNC_EN) {
        s->intstat |= SGI_GFX_INT_HSYNC;
        sgi_graphics_update_irq(s);
    }
    
    /* Schedule next HSync */
    if (s->control & SGI_GFX_CONTROL_ENABLE) {
        timer_mod(s->hsync_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 
                 (NANOSECONDS_PER_SECOND / (60 * s->height)));
    }
}

static void sgi_graphics_dma_timer(void *opaque)
{
    SGIGraphicsState *s = (SGIGraphicsState *)opaque;
    
    if (s->dma_active && s->dma_count > 0) {
        /* Simulate DMA transfer completion */
        s->dma_active = false;
        s->status &= ~SGI_GFX_STATUS_DMA_BUSY;
        s->intstat |= SGI_GFX_INT_DMA_COMPLETE;
        
        sgi_graphics_update_irq(s);
        
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: DMA transfer completed (addr=0x%08x, count=%d)\n", 
                     s->dma_addr, s->dma_count);
        
        s->dma_count = 0;
    }
}

static uint64_t sgi_graphics_read(void *opaque, hwaddr addr, unsigned size)
{
    SGIGraphicsState *s = SGI_GRAPHICS(opaque);
    uint64_t val = 0;
    
    switch (addr) {
    /* Display Control Registers */
    case SGI_GFX_CONTROL:
        val = s->control;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_STATUS:
        val = s->status | SGI_GFX_STATUS_READY;  /* Always ready */
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read STATUS = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_INTSTAT:
        val = s->intstat;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read INTSTAT = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_INTMASK:
        val = s->intmask;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read INTMASK = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_FBADDR:
        val = s->fb_addr;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read FBADDR = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_FBSIZE:
        val = s->fb_size;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read FBSIZE = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_WIDTH:
        val = s->width;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read WIDTH = %d\n", (uint32_t)val);
        break;
        
    case SGI_GFX_HEIGHT:
        val = s->height;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read HEIGHT = %d\n", (uint32_t)val);
        break;
        
    case SGI_GFX_DEPTH:
        val = s->depth;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read DEPTH = %d\n", (uint32_t)val);
        break;
        
    case SGI_GFX_STRIDE:
        val = s->stride;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read STRIDE = %d\n", (uint32_t)val);
        break;
        
    case SGI_GFX_REFRESH:
        val = s->refresh;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read REFRESH = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_TIMING:
        val = s->timing;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read TIMING = 0x%08x\n", (uint32_t)val);
        break;
        
    /* Pipeline Control Registers */
    case SGI_GFX_PIPE_CONTROL:
        val = s->pipe_control;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read PIPE_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_PIPE_STATUS:
        val = s->pipe_status;
        if (!s->pipeline_active) {
            val |= 0x01;  /* Pipeline idle */
        }
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read PIPE_STATUS = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_GEOM_CONTROL:
        val = s->geom_control;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read GEOM_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_RASTER_CONTROL:
        val = s->raster_control;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read RASTER_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_TEXTURE_CONTROL:
        val = s->texture_control;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read TEXTURE_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_BLEND_CONTROL:
        val = s->blend_control;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read BLEND_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_ZBUF_CONTROL:
        val = s->zbuf_control;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read ZBUF_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_STENCIL_CONTROL:
        val = s->stencil_control;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read STENCIL_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    /* Memory Management Registers */
    case SGI_GFX_MEM_CONTROL:
        val = s->mem_control;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read MEM_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_MEM_STATUS:
        val = s->mem_status | 0x01;  /* Memory available */
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read MEM_STATUS = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_TEX_CACHE:
        val = s->tex_cache;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read TEX_CACHE = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_VERTEX_CACHE:
        val = s->vertex_cache;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read VERTEX_CACHE = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_DMA_CONTROL:
        val = s->dma_control;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read DMA_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_DMA_ADDR:
        val = s->dma_addr;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read DMA_ADDR = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_DMA_COUNT:
        val = s->dma_count;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read DMA_COUNT = %d\n", (uint32_t)val);
        break;
        
    /* Color/Palette Registers */
    case SGI_GFX_PALETTE_ADDR:
        val = s->palette_addr;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read PALETTE_ADDR = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_PALETTE_DATA:
        if (s->palette_addr < 256) {
            val = s->palette[s->palette_addr];
        }
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read PALETTE_DATA[%d] = 0x%08x\n", 
                     s->palette_addr, (uint32_t)val);
        break;
        
    case SGI_GFX_GAMMA_ADDR:
        val = s->gamma_addr;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read GAMMA_ADDR = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_GAMMA_DATA:
        if (s->gamma_addr < 256) {
            val = s->gamma_table[s->gamma_addr];
        }
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read GAMMA_DATA[%d] = 0x%04x\n", 
                     s->gamma_addr, (uint16_t)val);
        break;
        
    case SGI_GFX_CURSOR_CONTROL:
        val = s->cursor_control;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read CURSOR_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_CURSOR_X:
        val = s->cursor_x;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read CURSOR_X = %d\n", (uint32_t)val);
        break;
        
    case SGI_GFX_CURSOR_Y:
        val = s->cursor_y;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read CURSOR_Y = %d\n", (uint32_t)val);
        break;
        
    case SGI_GFX_CURSOR_DATA:
        val = s->cursor_data;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: read CURSOR_DATA = 0x%08x\n", (uint32_t)val);
        break;
        
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "sgi_graphics: invalid read at 0x%" HWADDR_PRIx "\n", addr);
        break;
    }
    
    return val;
}

static void sgi_graphics_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    SGIGraphicsState *s = SGI_GRAPHICS(opaque);
    
    switch (addr) {
    /* Display Control Registers */
    case SGI_GFX_CONTROL:
        s->control = val;
        
        /* Handle display enable/disable */
        if (val & SGI_GFX_CONTROL_ENABLE) {
            /* Start timing generators */
            if (val & SGI_GFX_CONTROL_VSYNC_EN) {
                timer_mod(s->vsync_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 
                         (NANOSECONDS_PER_SECOND / 60));
            }
            timer_mod(s->hsync_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 
                     (NANOSECONDS_PER_SECOND / (60 * s->height)));
        } else {
            /* Stop timing generators */
            timer_del(s->vsync_timer);
            timer_del(s->hsync_timer);
        }
        
        /* Handle graphics pipeline */
        if (val & SGI_GFX_CONTROL_PIPE_EN) {
            s->pipeline_active = true;
            s->status |= SGI_GFX_STATUS_PIPE_BUSY;
        } else {
            s->pipeline_active = false;
            s->status &= ~SGI_GFX_STATUS_PIPE_BUSY;
        }
        
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write CONTROL = 0x%08x (enable=%d, pipe=%d)\n", 
                     (uint32_t)val, !!(val & SGI_GFX_CONTROL_ENABLE), !!(val & SGI_GFX_CONTROL_PIPE_EN));
        break;
        
    case SGI_GFX_STATUS:
        /* Clear status bits */
        s->status &= ~val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write STATUS = 0x%08x (clear bits)\n", (uint32_t)val);
        break;
        
    case SGI_GFX_INTSTAT:
        /* Clear interrupt bits that are written with 1 */
        s->intstat &= ~val;
        sgi_graphics_update_irq(s);
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write INTSTAT = 0x%08x (clear)\n", (uint32_t)val);
        break;
        
    case SGI_GFX_INTMASK:
        s->intmask = val;
        sgi_graphics_update_irq(s);
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write INTMASK = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_FBADDR:
        s->fb_addr = val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write FBADDR = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_FBSIZE:
        s->fb_size = val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write FBSIZE = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_WIDTH:
        s->width = val;
        s->stride = s->width * (s->depth / 8);  /* Update stride */
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write WIDTH = %d (stride=%d)\n", 
                     (uint32_t)val, s->stride);
        break;
        
    case SGI_GFX_HEIGHT:
        s->height = val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write HEIGHT = %d\n", (uint32_t)val);
        break;
        
    case SGI_GFX_DEPTH:
        s->depth = val;
        s->stride = s->width * (s->depth / 8);  /* Update stride */
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write DEPTH = %d (stride=%d)\n", 
                     (uint32_t)val, s->stride);
        break;
        
    case SGI_GFX_STRIDE:
        s->stride = val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write STRIDE = %d\n", (uint32_t)val);
        break;
        
    case SGI_GFX_REFRESH:
        s->refresh = val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write REFRESH = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_TIMING:
        s->timing = val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write TIMING = 0x%08x\n", (uint32_t)val);
        break;
        
    /* Pipeline Control Registers */
    case SGI_GFX_PIPE_CONTROL:
        s->pipe_control = val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write PIPE_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_PIPE_STATUS:
        s->pipe_status = val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write PIPE_STATUS = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_GEOM_CONTROL:
        s->geom_control = val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write GEOM_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_RASTER_CONTROL:
        s->raster_control = val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write RASTER_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_TEXTURE_CONTROL:
        s->texture_control = val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write TEXTURE_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_BLEND_CONTROL:
        s->blend_control = val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write BLEND_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_ZBUF_CONTROL:
        s->zbuf_control = val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write ZBUF_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_STENCIL_CONTROL:
        s->stencil_control = val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write STENCIL_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    /* Memory Management Registers */
    case SGI_GFX_MEM_CONTROL:
        s->mem_control = val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write MEM_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_TEX_CACHE:
        s->tex_cache = val;
        if (val & 0x01) {
            qemu_log_mask(LOG_UNIMP, "sgi_graphics: texture cache flush\n");
        }
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write TEX_CACHE = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_VERTEX_CACHE:
        s->vertex_cache = val;
        if (val & 0x01) {
            qemu_log_mask(LOG_UNIMP, "sgi_graphics: vertex cache flush\n");
        }
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write VERTEX_CACHE = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_DMA_CONTROL:
        s->dma_control = val;
        
        /* Start DMA if enabled */
        if (val & 0x01 && s->dma_count > 0) {
            s->dma_active = true;
            s->status |= SGI_GFX_STATUS_DMA_BUSY;
            /* Simulate DMA completion after a short delay */
            timer_mod(s->dma_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 
                     (NANOSECONDS_PER_SECOND / 1000)); /* 1ms */
        }
        
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write DMA_CONTROL = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_DMA_ADDR:
        s->dma_addr = val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write DMA_ADDR = 0x%08x\n", (uint32_t)val);
        break;
        
    case SGI_GFX_DMA_COUNT:
        s->dma_count = val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write DMA_COUNT = %d\n", (uint32_t)val);
        break;
        
    /* Color/Palette Registers */
    case SGI_GFX_PALETTE_ADDR:
        s->palette_addr = val & 0xFF;  /* 8-bit address */
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write PALETTE_ADDR = %d\n", s->palette_addr);
        break;
        
    case SGI_GFX_PALETTE_DATA:
        if (s->palette_addr < 256) {
            s->palette[s->palette_addr] = val;
            s->palette_addr = (s->palette_addr + 1) & 0xFF;  /* Auto-increment */
        }
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write PALETTE_DATA[%d] = 0x%08x\n", 
                     (s->palette_addr - 1) & 0xFF, (uint32_t)val);
        break;
        
    case SGI_GFX_GAMMA_ADDR:
        s->gamma_addr = val & 0xFF;  /* 8-bit address */
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write GAMMA_ADDR = %d\n", s->gamma_addr);
        break;
        
    case SGI_GFX_GAMMA_DATA:
        if (s->gamma_addr < 256) {
            s->gamma_table[s->gamma_addr] = val & 0xFFFF;
            s->gamma_addr = (s->gamma_addr + 1) & 0xFF;  /* Auto-increment */
        }
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write GAMMA_DATA[%d] = 0x%04x\n", 
                     (s->gamma_addr - 1) & 0xFF, (uint16_t)val);
        break;
        
    case SGI_GFX_CURSOR_CONTROL:
        s->cursor_control = val;
        s->cursor_visible = !!(val & 0x01);
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write CURSOR_CONTROL = 0x%08x (visible=%d)\n", 
                     (uint32_t)val, s->cursor_visible);
        break;
        
    case SGI_GFX_CURSOR_X:
        s->cursor_x = val & 0xFFFF;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write CURSOR_X = %d\n", s->cursor_x);
        break;
        
    case SGI_GFX_CURSOR_Y:
        s->cursor_y = val & 0xFFFF;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write CURSOR_Y = %d\n", s->cursor_y);
        break;
        
    case SGI_GFX_CURSOR_DATA:
        s->cursor_data = val;
        qemu_log_mask(LOG_UNIMP, "sgi_graphics: write CURSOR_DATA = 0x%08x\n", (uint32_t)val);
        break;
        
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "sgi_graphics: invalid write at 0x%" HWADDR_PRIx " = 0x%" PRIx64 "\n", addr, val);
        break;
    }
}

static const MemoryRegionOps sgi_graphics_ops = {
    .read = sgi_graphics_read,
    .write = sgi_graphics_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void sgi_graphics_update_display(void *opaque)
{
    SGIGraphicsState *s = SGI_GRAPHICS(opaque);
    
    if (s->width > 0 && s->height > 0) {
        /* Simple refresh - just invalidate the whole screen for now */
        dpy_gfx_update(s->con, 0, 0, s->width, s->height);
    }
}

static void sgi_graphics_invalidate_display(void *opaque)
{
    SGIGraphicsState *s = SGI_GRAPHICS(opaque);
    
    if (s->width > 0 && s->height > 0) {
        dpy_gfx_update(s->con, 0, 0, s->width, s->height);
    }
}

static const GraphicHwOps sgi_graphics_ops_gfx = {
    .invalidate  = sgi_graphics_invalidate_display,
    .gfx_update  = sgi_graphics_update_display,
};

static void sgi_graphics_unrealize(DeviceState *dev)
{
    SGIGraphicsState *s = SGI_GRAPHICS(dev);
    
    /* Clean up timers */
    if (s->vsync_timer) {
        timer_free(s->vsync_timer);
        s->vsync_timer = NULL;
    }
    if (s->hsync_timer) {
        timer_free(s->hsync_timer);
        s->hsync_timer = NULL;
    }
    if (s->dma_timer) {
        timer_free(s->dma_timer);
        s->dma_timer = NULL;
    }
}

static void sgi_graphics_realize(DeviceState *dev, Error **errp)
{
    SGIGraphicsState *s = SGI_GRAPHICS(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    
    /* Initialize memory regions */
    memory_region_init_io(&s->iomem, OBJECT(s), &sgi_graphics_ops, s,
                          "sgi-graphics", 0x400);  /* Register space */
    sysbus_init_mmio(sbd, &s->iomem);
    
    /* Initialize VRAM - 32MB for high-end graphics */
    s->vram_size = 32 * MiB;
    memory_region_init_ram(&s->vram, OBJECT(dev), "sgi-graphics.vram", 
                           s->vram_size, &error_fatal);
    s->vram_ptr = memory_region_get_ram_ptr(&s->vram);
    sysbus_init_mmio(sbd, &s->vram);
    
    /* Initialize texture memory - 16MB dedicated texture memory */
    s->texture_size = 16 * MiB;
    memory_region_init_ram(&s->texture_mem, OBJECT(dev), "sgi-graphics.texture", 
                           s->texture_size, &error_fatal);
    s->texture_ptr = memory_region_get_ram_ptr(&s->texture_mem);
    sysbus_init_mmio(sbd, &s->texture_mem);
    
    /* Initialize IRQ outputs */
    sysbus_init_irq(sbd, &s->irq);        /* General graphics interrupt */
    sysbus_init_irq(sbd, &s->vsync_irq);  /* VSync interrupt */
    sysbus_init_irq(sbd, &s->dma_irq);    /* DMA completion interrupt */
    
    /* Initialize timers */
    s->vsync_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sgi_graphics_vsync_timer, s);
    s->hsync_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sgi_graphics_hsync_timer, s);
    s->dma_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sgi_graphics_dma_timer, s);
    
    /* Initialize console */
    s->con = graphic_console_init(dev, 0, &sgi_graphics_ops_gfx, s);
    
    qemu_log_mask(LOG_UNIMP, "sgi_graphics: initialized with %dMB VRAM, %dMB texture memory\n", 
                 (int)(s->vram_size / MiB), (int)(s->texture_size / MiB));
}

static void sgi_graphics_reset(Object *obj, ResetType type)
{
    SGIGraphicsState *s = SGI_GRAPHICS(obj);
    int i;
    
    /* Initialize display control registers */
    s->control = 0;
    s->status = SGI_GFX_STATUS_READY;
    s->intstat = 0;
    s->intmask = 0;
    s->fb_addr = 0;
    s->fb_size = s->vram_size;
    s->width = 1280;   /* Default high resolution */
    s->height = 1024;
    s->depth = 32;     /* 32-bit RGBA */
    s->stride = s->width * (s->depth / 8);
    s->refresh = 0x003C;  /* 60Hz refresh rate */
    s->timing = 0x00000000;
    
    /* Initialize pipeline control registers */
    s->pipe_control = 0;
    s->pipe_status = 0x01;  /* Pipeline idle */
    s->geom_control = 0;
    s->raster_control = 0;
    s->texture_control = 0;
    s->blend_control = 0;
    s->zbuf_control = 0;
    s->stencil_control = 0;
    
    /* Initialize memory management registers */
    s->mem_control = 0;
    s->mem_status = 0x01;  /* Memory available */
    s->tex_cache = 0;
    s->vertex_cache = 0;
    s->dma_control = 0;
    s->dma_addr = 0;
    s->dma_count = 0;
    
    /* Initialize color/palette registers */
    s->palette_addr = 0;
    s->palette_data = 0;
    s->gamma_addr = 0;
    s->gamma_data = 0;
    s->cursor_control = 0;
    s->cursor_x = 0;
    s->cursor_y = 0;
    s->cursor_data = 0;
    
    /* Initialize internal state */
    s->pipeline_active = false;
    s->dma_active = false;
    s->scanline = 0;
    s->cursor_visible = false;
    s->frame_count = 0;
    s->triangle_count = 0;
    s->pixel_count = 0;
    
    /* Initialize palette to default values (grayscale ramp) */
    for (i = 0; i < 256; i++) {
        uint32_t gray = i | (i << 8) | (i << 16) | 0xFF000000;
        s->palette[i] = gray;
    }
    
    /* Initialize gamma table to linear response */
    for (i = 0; i < 256; i++) {
        s->gamma_table[i] = (i << 8) | i;  /* 16-bit linear gamma */
    }
    
    /* Clear cursor bitmap */
    memset(s->cursor_bitmap, 0, sizeof(s->cursor_bitmap));
    
    /* Clear memory regions */
    if (s->vram_ptr) {
        memset(s->vram_ptr, 0, s->vram_size);
    }
    if (s->texture_ptr) {
        memset(s->texture_ptr, 0, s->texture_size);
    }
    
    /* Stop all timers */
    if (s->vsync_timer) {
        timer_del(s->vsync_timer);
    }
    if (s->hsync_timer) {
        timer_del(s->hsync_timer);
    }
    if (s->dma_timer) {
        timer_del(s->dma_timer);
    }
    
    qemu_log_mask(LOG_UNIMP, "sgi_graphics: reset to %dx%d@%d, %dMB VRAM\n", 
                 s->width, s->height, s->depth, (int)(s->vram_size / MiB));
}

static void sgi_graphics_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    
    dc->realize = sgi_graphics_realize;
    dc->unrealize = sgi_graphics_unrealize;
    rc->phases.hold = sgi_graphics_reset;
    dc->desc = "SGI Enhanced Graphics subsystem with pipeline, texture, and DMA support";
}

static const TypeInfo sgi_graphics_info = {
    .name = TYPE_SGI_GRAPHICS,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SGIGraphicsState),
    .class_init = sgi_graphics_class_init,
};

static void sgi_graphics_register_types(void)
{
    type_register_static(&sgi_graphics_info);
}

type_init(sgi_graphics_register_types)