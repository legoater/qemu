/*
 * vfio based device assignment support
 *
 * Copyright Red Hat, Inc. 2012
 *
 * Authors:
 *  Alex Williamson <alex.williamson@redhat.com>
 *
 * This work is licensed under the terms of the GNU GPL, version 2.  See
 * the COPYING file in the top-level directory.
 *
 * Based on qemu-kvm device-assignment:
 *  Adapted for KVM by Qumranet.
 *  Copyright (c) 2007, Neocleus, Alex Novik (alex@neocleus.com)
 *  Copyright (c) 2007, Neocleus, Guy Zana (guy@neocleus.com)
 *  Copyright (C) 2008, Qumranet, Amit Shah (amit.shah@qumranet.com)
 *  Copyright (C) 2008, Red Hat, Amit Shah (amit.shah@redhat.com)
 *  Copyright (C) 2008, IBM, Muli Ben-Yehuda (muli@il.ibm.com)
 */

#include "qemu/osdep.h"
#include <linux/vfio.h>
#include <sys/ioctl.h>

#include "hw/core/hw-error.h"
#include "hw/core/iommu.h"
#include "hw/pci/msi.h"
#include "hw/pci/msix.h"
#include "hw/pci/pci_bridge.h"
#include "hw/pci/pci_host.h"
#include "hw/pci/pcie_port.h"
#include "hw/cxl/cxl.h"
#include "hw/cxl/cxl_host.h"
#include "hw/cxl/cxl_component.h"
#include "system/system.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/core/resettable.h"
#include "hw/vfio/vfio-cpr.h"
#include "migration/vmstate.h"
#include "migration/cpr.h"
#include "qobject/qdict.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qemu/range.h"
#include "qemu/units.h"
#include "system/kvm.h"
#include "pci.h"
#include "trace.h"
#include "qapi/error.h"
#include "migration/blocker.h"
#include "migration/qemu-file.h"
#include "system/iommufd.h"
#include "vfio-migration-internal.h"
#include "vfio-helpers.h"

/* "Raw" read of underlying config space. */
int vfio_pci_config_space_read(VFIOPCIDevice *vdev, off_t offset,
                               uint32_t size, void *data)
{
    return vdev->vbasedev.io_ops->region_read(&vdev->vbasedev,
                                              VFIO_PCI_CONFIG_REGION_INDEX,
                                              offset, size, data);
}

/* "Raw" write of underlying config space. */
int vfio_pci_config_space_write(VFIOPCIDevice *vdev, off_t offset,
                                uint32_t size, void *data)
{
    return vdev->vbasedev.io_ops->region_write(&vdev->vbasedev,
                                               VFIO_PCI_CONFIG_REGION_INDEX,
                                               offset, size, data, false);
}

void vfio_vga_write(void *opaque, hwaddr addr,
                           uint64_t data, unsigned size)
{
    VFIOVGARegion *region = opaque;
    VFIOVGA *vga = container_of(region, VFIOVGA, region[region->nr]);
    union {
        uint8_t byte;
        uint16_t word;
        uint32_t dword;
        uint64_t qword;
    } buf;
    off_t offset = vga->fd_offset + region->offset + addr;

    switch (size) {
    case 1:
        buf.byte = data;
        break;
    case 2:
        buf.word = cpu_to_le16(data);
        break;
    case 4:
        buf.dword = cpu_to_le32(data);
        break;
    default:
        hw_error("vfio: unsupported write size, %d bytes", size);
        break;
    }

    if (pwrite(vga->fd, &buf, size, offset) != size) {
        error_report("%s(,0x%"HWADDR_PRIx", 0x%"PRIx64", %d) failed: %m",
                     __func__, region->offset + addr, data, size);
    }

    trace_vfio_vga_write(region->offset + addr, data, size);
}

uint64_t vfio_vga_read(void *opaque, hwaddr addr, unsigned size)
{
    VFIOVGARegion *region = opaque;
    VFIOVGA *vga = container_of(region, VFIOVGA, region[region->nr]);
    union {
        uint8_t byte;
        uint16_t word;
        uint32_t dword;
        uint64_t qword;
    } buf;
    uint64_t data = 0;
    off_t offset = vga->fd_offset + region->offset + addr;

    if (pread(vga->fd, &buf, size, offset) != size) {
        error_report("%s(,0x%"HWADDR_PRIx", %d) failed: %m",
                     __func__, region->offset + addr, size);
        return (uint64_t)-1;
    }

    switch (size) {
    case 1:
        data = buf.byte;
        break;
    case 2:
        data = le16_to_cpu(buf.word);
        break;
    case 4:
        data = le32_to_cpu(buf.dword);
        break;
    default:
        hw_error("vfio: unsupported read size, %d bytes", size);
        break;
    }

    trace_vfio_vga_read(region->offset + addr, size, data);

    return data;
}

static const MemoryRegionOps vfio_vga_ops = {
    .read = vfio_vga_read,
    .write = vfio_vga_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/*
 * Expand memory region of sub-page(size < PAGE_SIZE) MMIO BAR to page
 * size if the BAR is in an exclusive page in host so that we could map
 * this BAR to guest. But this sub-page BAR may not occupy an exclusive
 * page in guest. So we should set the priority of the expanded memory
 * region to zero in case of overlap with BARs which share the same page
 * with the sub-page BAR in guest. Besides, we should also recover the
 * size of this sub-page BAR when its base address is changed in guest
 * and not page aligned any more.
 */
static void vfio_sub_page_bar_update_mapping(PCIDevice *pdev, int bar)
{
    VFIOPCIDevice *vdev = VFIO_PCI_DEVICE(pdev);
    VFIORegion *region = &vdev->bars[bar].region;
    MemoryRegion *mmap_mr, *region_mr, *base_mr;
    PCIIORegion *r;
    pcibus_t bar_addr;
    uint64_t size = region->size;

    /* Make sure that the whole region is allowed to be mmapped */
    if (region->nr_mmaps != 1 || !region->mmaps[0].mmap ||
        region->mmaps[0].size != region->size) {
        return;
    }

    r = &pdev->io_regions[bar];
    bar_addr = r->addr;
    base_mr = vdev->bars[bar].mr;
    region_mr = region->mem;
    mmap_mr = &region->mmaps[0].mem;

    /* If BAR is mapped and page aligned, update to fill PAGE_SIZE */
    if (bar_addr != PCI_BAR_UNMAPPED &&
        !(bar_addr & ~qemu_real_host_page_mask())) {
        size = qemu_real_host_page_size();
    }

    memory_region_transaction_begin();

    if (vdev->bars[bar].size < size) {
        memory_region_set_size(base_mr, size);
    }
    memory_region_set_size(region_mr, size);
    memory_region_set_size(mmap_mr, size);
    if (size != vdev->bars[bar].size && memory_region_is_mapped(base_mr)) {
        memory_region_del_subregion(r->address_space, base_mr);
        memory_region_add_subregion_overlap(r->address_space,
                                            bar_addr, base_mr, 0);
    }

    memory_region_transaction_commit();
}

/*
 * PCI config space
 */
uint32_t vfio_pci_read_config(PCIDevice *pdev, uint32_t addr, int len)
{
    VFIOPCIDevice *vdev = VFIO_PCI_DEVICE(pdev);
    VFIODevice *vbasedev = &vdev->vbasedev;
    uint32_t emu_bits = 0, emu_val = 0, phys_val = 0, val;

    memcpy(&emu_bits, vdev->emulated_config_bits + addr, len);
    emu_bits = le32_to_cpu(emu_bits);

    if (emu_bits) {
        emu_val = pci_default_read_config(pdev, addr, len);
    }

    if (~emu_bits & (0xffffffffU >> (32 - len * 8))) {
        ssize_t ret;

        ret = vfio_pci_config_space_read(vdev, addr, len, &phys_val);
        if (ret != len) {
            error_report("%s(%s, 0x%x, 0x%x) failed: %s",
                         __func__, vbasedev->name, addr, len,
                         strreaderror(ret));
            return -1;
        }
        phys_val = le32_to_cpu(phys_val);
    }

    val = (emu_val & emu_bits) | (phys_val & ~emu_bits);

    trace_vfio_pci_read_config(vdev->vbasedev.name, addr, len, val);

    return val;
}

static void vfio_cxl_decoder_changed(VFIOPCIDevice *vdev);
static void vfio_cxl_unmap_mem(VFIOPCIDevice *vdev);

/*
 * Return true if this config write sets a Function Level Reset bit the kernel
 * acts on: the PCIe Device Control FLR bit or the Advanced Features FLR bit.
 * FLR bits are write-1-to-trigger and self-clearing, so inspect the written
 * value rather than the post-write config.
 */
static bool vfio_cxl_flr_write(VFIOPCIDevice *vdev, uint32_t addr,
                               uint32_t val, int len)
{
    PCIDevice *pdev = &vdev->parent_obj;
    uint32_t off;

    if (pdev->exp.exp_cap) {
        /* PCI_EXP_DEVCTL_BCR_FLR (bit 15) is the high byte of Device Ctrl. */
        off = pdev->exp.exp_cap + PCI_EXP_DEVCTL + 1;
        if (off >= addr && off < addr + len &&
            ((val >> (8 * (off - addr))) & (PCI_EXP_DEVCTL_BCR_FLR >> 8))) {
            return true;
        }
    }
    if (vdev->cxl.af_offset) {
        off = vdev->cxl.af_offset + PCI_AF_CTRL;
        if (off >= addr && off < addr + len &&
            ((val >> (8 * (off - addr))) & PCI_AF_CTRL_FLR)) {
            return true;
        }
    }
    return false;
}

void vfio_pci_write_config(PCIDevice *pdev,
                           uint32_t addr, uint32_t val, int len)
{
    VFIOPCIDevice *vdev = VFIO_PCI_DEVICE(pdev);
    VFIODevice *vbasedev = &vdev->vbasedev;
    uint32_t val_le = cpu_to_le32(val);
    int ret;

    trace_vfio_pci_write_config(vdev->vbasedev.name, addr, val, len);

    /* Write everything to VFIO, let it filter out what we can't write */
    ret = vfio_pci_config_space_write(vdev, addr, len, &val_le);
    if (ret != len) {
        error_report("%s(%s, 0x%x, 0x%x, 0x%x) failed: %s",
                     __func__, vbasedev->name, addr, val, len,
                    strwriteerror(ret));
    }

    /* MSI/MSI-X Enabling/Disabling */
    if (pdev->cap_present & QEMU_PCI_CAP_MSI &&
        ranges_overlap(addr, len, pdev->msi_cap, vdev->msi_cap_size)) {
        int is_enabled, was_enabled = msi_enabled(pdev);

        pci_default_write_config(pdev, addr, val, len);

        is_enabled = msi_enabled(pdev);

        if (!was_enabled) {
            if (is_enabled) {
                vfio_pci_msi_enable(vdev);
            }
        } else {
            if (!is_enabled) {
                vfio_pci_msi_disable(vdev);
            } else {
                vfio_pci_msi_update(vdev);
            }
        }
    } else if (pdev->cap_present & QEMU_PCI_CAP_MSIX &&
        ranges_overlap(addr, len, pdev->msix_cap, MSIX_CAP_LENGTH)) {
        int is_enabled, was_enabled = msix_enabled(pdev);

        pci_default_write_config(pdev, addr, val, len);

        is_enabled = msix_enabled(pdev);

        if (!was_enabled && is_enabled) {
            vfio_pci_msix_enable(vdev);
        } else if (was_enabled && !is_enabled) {
            vfio_pci_msix_disable(vdev);
        }
    } else if (ranges_overlap(addr, len, PCI_BASE_ADDRESS_0, 24) ||
        range_covers_byte(addr, len, PCI_COMMAND)) {
        pcibus_t old_addr[PCI_NUM_REGIONS - 1];
        int bar;

        for (bar = 0; bar < PCI_ROM_SLOT; bar++) {
            old_addr[bar] = pdev->io_regions[bar].addr;
        }

        pci_default_write_config(pdev, addr, val, len);

        for (bar = 0; bar < PCI_ROM_SLOT; bar++) {
            if (old_addr[bar] != pdev->io_regions[bar].addr &&
                vdev->bars[bar].region.size > 0 &&
                vdev->bars[bar].region.size < qemu_real_host_page_size()) {
                vfio_sub_page_bar_update_mapping(pdev, bar);
            }
        }

        /*
         * A firmware-committed CXL decoder is already committed at boot, so no
         * guest control write triggers the HDM mapping. Map it once the guest
         * enables memory decoding, so the region enters the guest address space
         * and the IOAS while the device is live. On a clear of memory decoding,
         * withdraw the overlay: the kernel revokes the HDM PTEs on the same
         * write, so a retained memslot would fault a guest access during the
         * disabled interval onto a zapped VMA and stop the VM; the enable path
         * re-maps it.
         */
        if (vdev->cxl.enabled &&
            range_covers_byte(addr, len, PCI_COMMAND)) {
            if (pci_get_word(pdev->config + PCI_COMMAND) & PCI_COMMAND_MEMORY) {
                vfio_cxl_decoder_changed(vdev);
            } else {
                vfio_cxl_unmap_mem(vdev);
            }
        }
    } else {
        /* Write everything to QEMU to keep emulated bits correct */
        pci_default_write_config(pdev, addr, val, len);

        /*
         * A guest CXL reset is a write to the CXL Device DVSEC ctrl2 register,
         * forwarded to the kernel above, which re-commits this firmware-fixed
         * decoder. If the guest decommitted the decoder before the reset, which
         * unmapped the HDM memory, that re-commit is not otherwise visible to
         * QEMU, so rescan the decoder here to restore the mapping. Gated on
         * memory decoding still being enabled, like the enable path above.
         */
        if (vdev->cxl.enabled && vdev->cxl.dvsec_offset &&
            ranges_overlap(addr, len,
                           vdev->cxl.dvsec_offset +
                               offsetof(CXLDVSECDevice, ctrl2),
                           sizeof_field(CXLDVSECDevice, ctrl2)) &&
            (pci_get_word(pdev->config + PCI_COMMAND) & PCI_COMMAND_MEMORY)) {
            vfio_cxl_decoder_changed(vdev);
        }

        /*
         * A NoSoftRst- device the guest cycles D3hot->D0 has its physical
         * decoder restored by the kernel on resume, which re-commits this
         * firmware-fixed decoder just like a reset. That re-commit is not
         * otherwise visible to QEMU, so on the transition back to D0 rescan
         * the decoder to restore a mapping the guest dropped before it
         * suspended. Gated on memory decoding, like the paths above.
         */
        if (vdev->cxl.enabled && pdev->pm_cap &&
            range_covers_byte(addr, len, pdev->pm_cap + PCI_PM_CTRL) &&
            (pci_get_word(pdev->config + pdev->pm_cap + PCI_PM_CTRL) &
             PCI_PM_CTRL_STATE_MASK) == 0 &&
            (pci_get_word(pdev->config + PCI_COMMAND) & PCI_COMMAND_MEMORY)) {
            vfio_cxl_decoder_changed(vdev);
        }

        /*
         * A Function Level Reset the guest triggers through the PCIe Device
         * Control or Advanced Features FLR bit is forwarded to the kernel,
         * which re-commits this firmware-fixed decoder just like a CXL reset.
         * That re-commit is not otherwise visible to QEMU, so rescan the
         * decoder to restore a mapping the guest dropped before the FLR. Gated
         * on memory decoding, like the paths above.
         */
        if (vdev->cxl.enabled && vfio_cxl_flr_write(vdev, addr, val, len) &&
            (pci_get_word(pdev->config + PCI_COMMAND) & PCI_COMMAND_MEMORY)) {
            vfio_cxl_decoder_changed(vdev);
        }
    }
}

static void vfio_bar_prepare(VFIOPCIDevice *vdev, int nr)
{
    VFIOBAR *bar = &vdev->bars[nr];

    uint32_t pci_bar;
    int ret;

    /* Skip both unimplemented BARs and the upper half of 64bit BARS. */
    if (!bar->region.size) {
        return;
    }

    /* Determine what type of BAR this is for registration */
    ret = vfio_pci_config_space_read(vdev, PCI_BASE_ADDRESS_0 + (4 * nr),
                                     sizeof(pci_bar), &pci_bar);
    if (ret != sizeof(pci_bar)) {
        error_report("vfio: Failed to read BAR %d: %s", nr, strreaderror(ret));
        return;
    }

    pci_bar = le32_to_cpu(pci_bar);
    bar->ioport = (pci_bar & PCI_BASE_ADDRESS_SPACE_IO);
    bar->mem64 = bar->ioport ? 0 : (pci_bar & PCI_BASE_ADDRESS_MEM_TYPE_64);
    bar->type = pci_bar & (bar->ioport ? ~PCI_BASE_ADDRESS_IO_MASK :
                                         ~PCI_BASE_ADDRESS_MEM_MASK);
    bar->size = bar->region.size;

    /* IO regions are sync, memory can be async */
    bar->region.post_wr = (bar->ioport == 0);
}

static void vfio_bars_prepare(VFIOPCIDevice *vdev)
{
    int i;

    for (i = 0; i < PCI_ROM_SLOT; i++) {
        vfio_bar_prepare(vdev, i);
    }
}

static void vfio_bar_register(VFIOPCIDevice *vdev, int nr)
{
    PCIDevice *pdev = PCI_DEVICE(vdev);
    VFIOBAR *bar = &vdev->bars[nr];
    char *name;

    if (!bar->size) {
        return;
    }

    bar->mr = g_new0(MemoryRegion, 1);
    name = g_strdup_printf("%s base BAR %d", vdev->vbasedev.name, nr);
    memory_region_init_io(bar->mr, OBJECT(vdev), NULL, NULL, name, bar->size);
    g_free(name);

    if (bar->region.size) {
        memory_region_add_subregion(bar->mr, 0, bar->region.mem);

        if (vfio_region_mmap(&bar->region, true)) {
            error_report("Failed to mmap %s BAR %d. Performance may be slow",
                         vdev->vbasedev.name, nr);
        }
    }

    pci_register_bar(pdev, nr, bar->type, bar->mr);
}

static void vfio_bars_register(VFIOPCIDevice *vdev)
{
    int i;

    for (i = 0; i < PCI_ROM_SLOT; i++) {
        vfio_bar_register(vdev, i);
    }
}

void vfio_pci_bars_exit(VFIOPCIDevice *vdev)
{
    PCIDevice *pdev = PCI_DEVICE(vdev);
    int i;

    for (i = 0; i < PCI_ROM_SLOT; i++) {
        VFIOBAR *bar = &vdev->bars[i];

        vfio_bar_quirk_exit(vdev, i);
        vfio_region_exit(&bar->region);
        if (bar->region.size) {
            memory_region_del_subregion(bar->mr, bar->region.mem);
        }
    }

    if (vdev->vga) {
        pci_unregister_vga(pdev);
        vfio_vga_quirk_exit(vdev);
    }
}

static void vfio_bars_finalize(VFIOPCIDevice *vdev)
{
    int i;

    for (i = 0; i < PCI_ROM_SLOT; i++) {
        VFIOBAR *bar = &vdev->bars[i];

        vfio_bar_quirk_finalize(vdev, i);
        vfio_region_finalize(&bar->region);
        if (bar->mr) {
            assert(bar->size);
            object_unparent(OBJECT(bar->mr));
            g_free(bar->mr);
            bar->mr = NULL;
        }
    }

    if (vdev->vga) {
        vfio_vga_quirk_finalize(vdev);
        g_free(vdev->vga);
        vdev->vga = NULL;
    }
}

void vfio_pci_pre_reset(VFIOPCIDevice *vdev)
{
    PCIDevice *pdev = PCI_DEVICE(vdev);
    uint32_t val;
    uint16_t cmd;

    vfio_pci_irq_disable(vdev);

    /*
     * Stop any ongoing DMA by disconnecting I/O, MMIO, and bus master.
     * Also put INTx Disable in known state.
     */
    val = vfio_pci_read_config(pdev, PCI_COMMAND, 2);
    if (val != (uint32_t)-1) {
        cmd = val;
        cmd &= ~(PCI_COMMAND_IO | PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER |
                 PCI_COMMAND_INTX_DISABLE);
        vfio_pci_write_config(pdev, PCI_COMMAND, cmd, 2);
    }

    /* Make sure the device is in D0 */
    if (pdev->pm_cap) {
        uint16_t pmcsr;
        uint8_t state;

        val = vfio_pci_read_config(pdev, pdev->pm_cap + PCI_PM_CTRL, 2);
        if (val == (uint32_t)-1) {
            return;
        }
        pmcsr = val;
        state = pmcsr & PCI_PM_CTRL_STATE_MASK;
        if (state) {
            pmcsr &= ~PCI_PM_CTRL_STATE_MASK;
            vfio_pci_write_config(pdev, pdev->pm_cap + PCI_PM_CTRL, pmcsr, 2);
            /* vfio handles the necessary delay here */
            val = vfio_pci_read_config(pdev, pdev->pm_cap + PCI_PM_CTRL, 2);
            if (val == (uint32_t)-1) {
                return;
            }
            pmcsr = val;
            state = pmcsr & PCI_PM_CTRL_STATE_MASK;
            if (state) {
                error_report("vfio: Unable to power on device, stuck in D%d",
                             state);
            }
        }
    }
}

void vfio_pci_post_reset(VFIOPCIDevice *vdev)
{
    VFIODevice *vbasedev = &vdev->vbasedev;
    Error *err = NULL;
    int ret, nr;

    if (!vfio_pci_intx_enable(vdev, &err)) {
        error_reportf_err(err, VFIO_MSG_PREFIX, vdev->vbasedev.name);
    }

    for (nr = 0; nr < PCI_NUM_REGIONS - 1; ++nr) {
        off_t addr = PCI_BASE_ADDRESS_0 + (4 * nr);
        uint32_t val = 0;
        uint32_t len = sizeof(val);

        ret = vfio_pci_config_space_write(vdev, addr, len, &val);
        if (ret != len) {
            error_report("%s(%s) reset bar %d failed: %s", __func__,
                         vbasedev->name, nr, strwriteerror(ret));
        }
    }

    vfio_quirk_reset(vdev);
}

bool vfio_pci_host_match(PCIHostDeviceAddress *addr, const char *name)
{
    char tmp[36];

    sprintf(tmp, "%04x:%02x:%02x.%1x", addr->domain,
            addr->bus, addr->slot, addr->function);

    return (strcmp(tmp, name) == 0);
}

int vfio_pci_get_pci_hot_reset_info(VFIOPCIDevice *vdev,
                                    struct vfio_pci_hot_reset_info **info_p)
{
    struct vfio_pci_hot_reset_info *info;
    int ret, count;

    assert(info_p && !*info_p);

    info = g_malloc0(sizeof(*info));
    info->argsz = sizeof(*info);

    ret = ioctl(vdev->vbasedev.fd, VFIO_DEVICE_GET_PCI_HOT_RESET_INFO, info);
    if (ret && errno != ENOSPC) {
        ret = -errno;
        g_free(info);
        if (!vdev->has_pm_reset) {
            error_report("vfio: Cannot reset device %s, "
                         "no available reset mechanism.", vdev->vbasedev.name);
        }
        return ret;
    }

    count = info->count;
    info = g_realloc(info, sizeof(*info) + (count * sizeof(info->devices[0])));
    info->argsz = sizeof(*info) + (count * sizeof(info->devices[0]));

    ret = ioctl(vdev->vbasedev.fd, VFIO_DEVICE_GET_PCI_HOT_RESET_INFO, info);
    if (ret) {
        ret = -errno;
        g_free(info);
        error_report("vfio: hot reset info failed: %m");
        return ret;
    }

    *info_p = info;
    return 0;
}

static int vfio_pci_hot_reset(VFIOPCIDevice *vdev, bool single)
{
    VFIODevice *vbasedev = &vdev->vbasedev;
    const VFIOIOMMUClass *vioc = VFIO_IOMMU_GET_CLASS(vbasedev->bcontainer);

    return vioc->pci_hot_reset(vbasedev, single);
}

/*
 * We want to differentiate hot reset of multiple in-use devices vs hot reset
 * of a single in-use device.  VFIO_DEVICE_RESET will already handle the case
 * of doing hot resets when there is only a single device per bus.  The in-use
 * here refers to how many VFIODevices are affected.  A hot reset that affects
 * multiple devices, but only a single in-use device, means that we can call
 * it from our bus ->reset() callback since the extent is effectively a single
 * device.  This allows us to make use of it in the hotplug path.  When there
 * are multiple in-use devices, we can only trigger the hot reset during a
 * system reset and thus from our reset handler.  We separate _one vs _multi
 * here so that we don't overlap and do a double reset on the system reset
 * path where both our reset handler and ->reset() callback are used.  Calling
 * _one() will only do a hot reset for the one in-use devices case, calling
 * _multi() will do nothing if a _one() would have been sufficient.
 */
static int vfio_pci_hot_reset_one(VFIOPCIDevice *vdev)
{
    return vfio_pci_hot_reset(vdev, true);
}

static int vfio_pci_hot_reset_multi(VFIODevice *vbasedev)
{
    VFIOPCIDevice *vdev = container_of(vbasedev, VFIOPCIDevice, vbasedev);
    return vfio_pci_hot_reset(vdev, false);
}

static void vfio_pci_compute_needs_reset(VFIODevice *vbasedev)
{
    VFIOPCIDevice *vdev = container_of(vbasedev, VFIOPCIDevice, vbasedev);
    if (!vbasedev->reset_works || (!vdev->has_flr && vdev->has_pm_reset)) {
        vbasedev->needs_reset = true;
    }
}

static Object *vfio_pci_get_object(VFIODevice *vbasedev)
{
    VFIOPCIDevice *vdev = container_of(vbasedev, VFIOPCIDevice, vbasedev);

    return OBJECT(vdev);
}

static bool vfio_msix_present(void *opaque, int version_id)
{
    PCIDevice *pdev = opaque;

    return msix_present(pdev);
}

static bool vfio_display_migration_needed(void *opaque)
{
    VFIOPCIDevice *vdev = opaque;

    /*
     * We need to migrate the VFIODisplay object if ramfb *migration* was
     * explicitly requested (in which case we enforced both ramfb=on and
     * display=on), or ramfb migration was left at the default "auto"
     * setting, and *ramfb* was explicitly requested (in which case we
     * enforced display=on).
     */
    return vdev->ramfb_migrate == ON_OFF_AUTO_ON ||
        (vdev->ramfb_migrate == ON_OFF_AUTO_AUTO && vdev->enable_ramfb);
}

static const VMStateDescription vmstate_vfio_display = {
    .name = "VFIOPCIDevice/VFIODisplay",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = vfio_display_migration_needed,
    .fields = (const VMStateField[]){
        VMSTATE_STRUCT_POINTER(dpy, VFIOPCIDevice, vfio_display_vmstate,
                               VFIODisplay),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_vfio_pci_config = {
    .name = "VFIOPCIDevice",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_PCI_DEVICE(parent_obj, VFIOPCIDevice),
        VMSTATE_MSIX_TEST(parent_obj, VFIOPCIDevice, vfio_msix_present),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_vfio_display,
        NULL
    }
};

static int vfio_pci_save_config(VFIODevice *vbasedev, QEMUFile *f, Error **errp)
{
    VFIOPCIDevice *vdev = container_of(vbasedev, VFIOPCIDevice, vbasedev);

    return vmstate_save_state(f, &vmstate_vfio_pci_config, vdev, NULL,
                              errp);
}

static int vfio_pci_load_config(VFIODevice *vbasedev, QEMUFile *f)
{
    VFIOPCIDevice *vdev = container_of(vbasedev, VFIOPCIDevice, vbasedev);
    PCIDevice *pdev = PCI_DEVICE(vdev);
    pcibus_t old_addr[PCI_NUM_REGIONS - 1];
    int bar, ret;
    Error *local_err = NULL;

    for (bar = 0; bar < PCI_ROM_SLOT; bar++) {
        old_addr[bar] = pdev->io_regions[bar].addr;
    }

    ret = vmstate_load_state(f, &vmstate_vfio_pci_config, vdev, 1,
                             &local_err);
    if (ret) {
        error_report_err(local_err);
        return ret;
    }

    vfio_pci_write_config(pdev, PCI_COMMAND,
                          pci_get_word(pdev->config + PCI_COMMAND), 2);

    for (bar = 0; bar < PCI_ROM_SLOT; bar++) {
        /*
         * The address may not be changed in some scenarios
         * (e.g. the VF driver isn't loaded in VM).
         */
        if (old_addr[bar] != pdev->io_regions[bar].addr &&
            vdev->bars[bar].region.size > 0 &&
            vdev->bars[bar].region.size < qemu_real_host_page_size()) {
            vfio_sub_page_bar_update_mapping(pdev, bar);
        }
    }

    if (msi_enabled(pdev)) {
        vfio_pci_msi_enable(vdev);
    } else if (msix_enabled(pdev)) {
        vfio_pci_msix_enable(vdev);
    }

    return ret;
}

/* Transform from VFIODevice to VFIOPCIDevice. Return NULL if fails. */
VFIOPCIDevice *vfio_pci_from_vfio_device(VFIODevice *vbasedev)
{
    if (vbasedev && vbasedev->type == VFIO_DEVICE_TYPE_PCI) {
        return container_of(vbasedev, VFIOPCIDevice, vbasedev);
    }
    return NULL;
}

void vfio_pci_bar_update_sub_page_mappings(VFIOPCIDevice *vdev)
{
    PCIDevice *pdev = PCI_DEVICE(vdev);
    int page_size = qemu_real_host_page_size();
    int bar;

    for (bar = 0; bar < PCI_ROM_SLOT; bar++) {
        PCIIORegion *r = &pdev->io_regions[bar];
        if (r->addr != PCI_BAR_UNMAPPED && r->size > 0 && r->size < page_size) {
            vfio_sub_page_bar_update_mapping(pdev, bar);
        }
    }
}

static VFIODeviceOps vfio_pci_ops = {
    .vfio_compute_needs_reset = vfio_pci_compute_needs_reset,
    .vfio_hot_reset_multi = vfio_pci_hot_reset_multi,
    .vfio_eoi = vfio_pci_intx_eoi,
    .vfio_get_object = vfio_pci_get_object,
    .vfio_save_config = vfio_pci_save_config,
    .vfio_load_config = vfio_pci_load_config,
};

bool vfio_populate_vga(VFIOPCIDevice *vdev, Error **errp)
{
    VFIODevice *vbasedev = &vdev->vbasedev;
    struct vfio_region_info *reg_info = NULL;
    int ret;

    ret = vfio_device_get_region_info(vbasedev, VFIO_PCI_VGA_REGION_INDEX, &reg_info);
    if (ret) {
        error_setg_errno(errp, -ret,
                         "failed getting region info for VGA region index %d",
                         VFIO_PCI_VGA_REGION_INDEX);
        return false;
    }

    if (!(reg_info->flags & VFIO_REGION_INFO_FLAG_READ) ||
        !(reg_info->flags & VFIO_REGION_INFO_FLAG_WRITE) ||
        reg_info->size < 0xbffff + 1) {
        error_setg(errp, "unexpected VGA info, flags 0x%lx, size 0x%lx",
                   (unsigned long)reg_info->flags,
                   (unsigned long)reg_info->size);
        return false;
    }

    vdev->vga = g_new0(VFIOVGA, 1);

    vdev->vga->fd_offset = reg_info->offset;
    vdev->vga->fd = vdev->vbasedev.fd;

    vdev->vga->region[QEMU_PCI_VGA_MEM].offset = QEMU_PCI_VGA_MEM_BASE;
    vdev->vga->region[QEMU_PCI_VGA_MEM].nr = QEMU_PCI_VGA_MEM;
    QLIST_INIT(&vdev->vga->region[QEMU_PCI_VGA_MEM].quirks);

    memory_region_init_io(&vdev->vga->region[QEMU_PCI_VGA_MEM].mem,
                          OBJECT(vdev), &vfio_vga_ops,
                          &vdev->vga->region[QEMU_PCI_VGA_MEM],
                          "vfio-vga-mmio@0xa0000",
                          QEMU_PCI_VGA_MEM_SIZE);

    vdev->vga->region[QEMU_PCI_VGA_IO_LO].offset = QEMU_PCI_VGA_IO_LO_BASE;
    vdev->vga->region[QEMU_PCI_VGA_IO_LO].nr = QEMU_PCI_VGA_IO_LO;
    QLIST_INIT(&vdev->vga->region[QEMU_PCI_VGA_IO_LO].quirks);

    memory_region_init_io(&vdev->vga->region[QEMU_PCI_VGA_IO_LO].mem,
                          OBJECT(vdev), &vfio_vga_ops,
                          &vdev->vga->region[QEMU_PCI_VGA_IO_LO],
                          "vfio-vga-io@0x3b0",
                          QEMU_PCI_VGA_IO_LO_SIZE);

    vdev->vga->region[QEMU_PCI_VGA_IO_HI].offset = QEMU_PCI_VGA_IO_HI_BASE;
    vdev->vga->region[QEMU_PCI_VGA_IO_HI].nr = QEMU_PCI_VGA_IO_HI;
    QLIST_INIT(&vdev->vga->region[QEMU_PCI_VGA_IO_HI].quirks);

    memory_region_init_io(&vdev->vga->region[QEMU_PCI_VGA_IO_HI].mem,
                          OBJECT(vdev), &vfio_vga_ops,
                          &vdev->vga->region[QEMU_PCI_VGA_IO_HI],
                          "vfio-vga-io@0x3c0",
                          QEMU_PCI_VGA_IO_HI_SIZE);

    return true;
}

bool vfio_pci_populate_device(VFIOPCIDevice *vdev, Error **errp)
{
    PCIDevice *pdev = PCI_DEVICE(vdev);
    VFIODevice *vbasedev = &vdev->vbasedev;
    struct vfio_region_info *reg_info = NULL;
    struct vfio_irq_info irq_info;
    int i, ret = -1;

    /* Sanity check device */
    if (!(vbasedev->flags & VFIO_DEVICE_FLAGS_PCI)) {
        error_setg(errp, "this isn't a PCI device");
        return false;
    }

    if (vbasedev->num_initial_regions < VFIO_PCI_CONFIG_REGION_INDEX + 1) {
        error_setg(errp, "unexpected number of io regions %u",
                   vbasedev->num_initial_regions);
        return false;
    }

    if (vbasedev->num_irqs < VFIO_PCI_MSIX_IRQ_INDEX + 1) {
        error_setg(errp, "unexpected number of irqs %u", vbasedev->num_irqs);
        return false;
    }

    for (i = VFIO_PCI_BAR0_REGION_INDEX; i < VFIO_PCI_ROM_REGION_INDEX; i++) {
        char *name = g_strdup_printf("%s BAR %d", vbasedev->name, i);

        ret = vfio_region_setup(OBJECT(vdev), vbasedev,
                                &vdev->bars[i].region, i, name, errp);
        g_free(name);

        if (ret) {
            return false;
        }

        QLIST_INIT(&vdev->bars[i].quirks);
    }

    ret = vfio_device_get_region_info(vbasedev,
                                      VFIO_PCI_CONFIG_REGION_INDEX, &reg_info);
    if (ret) {
        error_setg_errno(errp, -ret, "failed to get config info");
        return false;
    }

    trace_vfio_pci_populate_device_config(vdev->vbasedev.name,
                                      (unsigned long)reg_info->size,
                                      (unsigned long)reg_info->offset,
                                      (unsigned long)reg_info->flags);

    vdev->config_size = reg_info->size;
    if (vdev->config_size == PCI_CONFIG_SPACE_SIZE) {
        pdev->cap_present &= ~QEMU_PCI_CAP_EXPRESS;
    }
    vdev->config_offset = reg_info->offset;

    if (vdev->features & VFIO_FEATURE_ENABLE_VGA) {
        if (!vfio_populate_vga(vdev, errp)) {
            error_append_hint(errp, "device does not support "
                              "requested feature x-vga\n");
            return false;
        }
    }

    ret = vfio_device_get_irq_info(vbasedev, VFIO_PCI_ERR_IRQ_INDEX, &irq_info);
    if (ret) {
        /* This can fail for an old kernel or legacy PCI dev */
        trace_vfio_pci_populate_device_get_irq_info_failure(strerror(-ret));
    } else if (irq_info.count == 1) {
        vdev->pci_aer = true;
    } else {
        warn_report(VFIO_MSG_PREFIX
                    "Could not enable error recovery for the device",
                    vbasedev->name);
    }

    return true;
}

static void vfio_cxl_teardown(VFIOPCIDevice *vdev);

void vfio_pci_put_device(VFIOPCIDevice *vdev)
{
    VFIODevice *vbasedev = &vdev->vbasedev;

    trace_vfio_pci_put_device(vbasedev->name);
    vfio_cxl_teardown(vdev);
    vfio_display_finalize(vdev);
    vfio_bars_finalize(vdev);
    vfio_cpr_pci_unregister_device(vdev);
    g_free(vdev->emulated_config_bits);
    vdev->emulated_config_bits = NULL;
    g_free(vdev->rom);
    vdev->rom = NULL;
    /*
     * XXX Leaking igd_opregion is not an oversight, we can't remove the
     * fw_cfg entry therefore leaking this allocation seems like the safest
     * option.
     *
     * g_free(vdev->igd_opregion);
     */

    vfio_device_detach(&vdev->vbasedev);

    vfio_device_free_name(&vdev->vbasedev);
    g_free(vdev->msix);
    vdev->msix = NULL;
}

void vfio_pci_config_register_vga(VFIOPCIDevice *vdev)
{
    PCIDevice *pdev = PCI_DEVICE(vdev);
    assert(vdev->vga != NULL);

    pci_register_vga(pdev, &vdev->vga->region[QEMU_PCI_VGA_MEM].mem,
                     &vdev->vga->region[QEMU_PCI_VGA_IO_LO].mem,
                     &vdev->vga->region[QEMU_PCI_VGA_IO_HI].mem);
}

bool vfio_pci_config_setup(VFIOPCIDevice *vdev, Error **errp)
{
    PCIDevice *pdev = PCI_DEVICE(vdev);
    VFIODevice *vbasedev = &vdev->vbasedev;
    uint32_t config_space_size;
    int ret;

    config_space_size = MIN(pci_config_size(pdev), vdev->config_size);

    /* Get a copy of config space */
    ret = vfio_pci_config_space_read(vdev, 0, config_space_size,
                                     pdev->config);
    if (ret < (int)config_space_size) {
        ret = ret < 0 ? -ret : EFAULT;
        error_setg_errno(errp, ret, "failed to read device config space");
        return false;
    }

    /* vfio emulates a lot for us, but some bits need extra love */
    vdev->emulated_config_bits = g_malloc0(vdev->config_size);

    /* QEMU can choose to expose the ROM or not */
    memset(vdev->emulated_config_bits + PCI_ROM_ADDRESS, 0xff, 4);
    /* QEMU can also add or extend BARs */
    memset(vdev->emulated_config_bits + PCI_BASE_ADDRESS_0, 0xff, 6 * 4);

    /*
     * The PCI spec reserves vendor ID 0xffff as an invalid value.  The
     * device ID is managed by the vendor and need only be a 16-bit value.
     * Allow any 16-bit value for subsystem so they can be hidden or changed.
     */
    if (vdev->vendor_id != PCI_ANY_ID) {
        if (vdev->vendor_id >= 0xffff) {
            error_setg(errp, "invalid PCI vendor ID provided");
            return false;
        }
        vfio_pci_cap_add_emulated_word(vdev, PCI_VENDOR_ID, vdev->vendor_id, ~0);
        trace_vfio_pci_emulated_vendor_id(vbasedev->name, vdev->vendor_id);
    } else {
        vdev->vendor_id = pci_get_word(pdev->config + PCI_VENDOR_ID);
    }

    if (vdev->device_id != PCI_ANY_ID) {
        if (vdev->device_id > 0xffff) {
            error_setg(errp, "invalid PCI device ID provided");
            return false;
        }
        vfio_pci_cap_add_emulated_word(vdev, PCI_DEVICE_ID, vdev->device_id, ~0);
        trace_vfio_pci_emulated_device_id(vbasedev->name, vdev->device_id);
    } else {
        vdev->device_id = pci_get_word(pdev->config + PCI_DEVICE_ID);
    }

    if (vdev->sub_vendor_id != PCI_ANY_ID) {
        if (vdev->sub_vendor_id > 0xffff) {
            error_setg(errp, "invalid PCI subsystem vendor ID provided");
            return false;
        }
        vfio_pci_cap_add_emulated_word(vdev, PCI_SUBSYSTEM_VENDOR_ID,
                               vdev->sub_vendor_id, ~0);
        trace_vfio_pci_emulated_sub_vendor_id(vbasedev->name,
                                              vdev->sub_vendor_id);
    }

    if (vdev->sub_device_id != PCI_ANY_ID) {
        if (vdev->sub_device_id > 0xffff) {
            error_setg(errp, "invalid PCI subsystem device ID provided");
            return false;
        }
        vfio_pci_cap_add_emulated_word(vdev, PCI_SUBSYSTEM_ID, vdev->sub_device_id, ~0);
        trace_vfio_pci_emulated_sub_device_id(vbasedev->name,
                                              vdev->sub_device_id);
    }

    /*
     * Class code is a 24-bit value at config space 0x09. Allow overriding it
     * with any 24-bit value.
     */
    if (vdev->class_code != PCI_ANY_ID) {
        if (vdev->class_code > 0xffffff) {
            error_setg(errp, "invalid PCI class code provided");
            return false;
        }
        /* Higher 24 bits of PCI_CLASS_REVISION are class code */
        vfio_pci_cap_add_emulated_long(vdev, PCI_CLASS_REVISION,
                               vdev->class_code << 8, ~0xff);
        trace_vfio_pci_emulated_class_code(vbasedev->name, vdev->class_code);
    } else {
        vdev->class_code = pci_get_long(pdev->config + PCI_CLASS_REVISION) >> 8;
    }

    /* QEMU can change multi-function devices to single function, or reverse */
    vdev->emulated_config_bits[PCI_HEADER_TYPE] =
                                              PCI_HEADER_TYPE_MULTI_FUNCTION;

    /* Restore or clear multifunction, this is always controlled by QEMU */
    if (pdev->cap_present & QEMU_PCI_CAP_MULTIFUNCTION) {
        pdev->config[PCI_HEADER_TYPE] |= PCI_HEADER_TYPE_MULTI_FUNCTION;
    } else {
        pdev->config[PCI_HEADER_TYPE] &= ~PCI_HEADER_TYPE_MULTI_FUNCTION;
    }

    /*
     * Clear host resource mapping info.  If we choose not to register a
     * BAR, such as might be the case with the option ROM, we can get
     * confusing, unwritable, residual addresses from the host here.
     */
    memset(&pdev->config[PCI_BASE_ADDRESS_0], 0, 24);
    memset(&pdev->config[PCI_ROM_ADDRESS], 0, 4);

    vfio_pci_size_rom(vdev);

    vfio_bars_prepare(vdev);

    if (!vfio_pci_msix_early_setup(vdev, errp)) {
        return false;
    }

    vfio_bars_register(vdev);

    if (vdev->vga && vfio_is_vga(vdev)) {
        vfio_pci_config_register_vga(vdev);
    }

    return true;
}

/*
 * Walk the endpoint's ancestor bridges up to its pxb-cxl host bridge. A CXL
 * switch in the path is rejected: the guest would then have to program switch
 * decoders, which the passthrough model does not yet cover. This is the single
 * place the supported-topology assumption lives, so switch support later
 * relaxes it here.
 */
static PXBCXLDev *vfio_cxl_find_pxb(VFIOPCIDevice *vdev, Error **errp)
{
    PCIBus *bus = pci_get_bus(&vdev->parent_obj);

    if (!object_dynamic_cast(OBJECT(bus), TYPE_CXL_BUS)) {
        error_setg(errp,
                   "vfio-cxl: %s: endpoint is not on a CXL root port (cxl-rp)",
                   vdev->vbasedev.name);
        return NULL;
    }

    for (; bus; ) {
        PCIDevice *bridge = bus->parent_dev;

        if (!bridge) {
            break;
        }
        if (object_dynamic_cast(OBJECT(bridge), TYPE_CXL_USP) ||
            object_dynamic_cast(OBJECT(bridge), TYPE_CXL_DSP)) {
            error_setg(errp,
                       "vfio-cxl: %s: switch-attached topology not supported",
                       vdev->vbasedev.name);
            return NULL;
        }
        if (object_dynamic_cast(OBJECT(bridge), TYPE_PXB_CXL_DEV)) {
            return PXB_CXL_DEV(bridge);
        }
        if (pci_bus_is_root(bus)) {
            break;
        }
        bus = pci_get_bus(bridge);
    }

    error_setg(errp, "vfio-cxl: %s: not attached below a pxb-cxl host bridge",
               vdev->vbasedev.name);
    return NULL;
}

/*
 * Only guest's endpoint decoder is programmed, so the host bridge must stay in
 * HDM passthrough mode. Reject anything else at realize, before a mapping is
 * built. cxl_get_hb_passthrough() reflects reset state and is not
 * settled yet here, so gate on the static hdm_for_passthrough property.
 */
static bool vfio_cxl_check_topology(VFIOPCIDevice *vdev, Error **errp)
{
    PXBCXLDev *pxb = vfio_cxl_find_pxb(vdev, errp);

    if (!pxb) {
        return false;
    }
    if (!pxb->hdm_for_passthrough) {
          error_setg(errp,
                     "vfio-cxl: %s: the pxb-cxl must have hdm_for_passthrough set",
                     vdev->vbasedev.name);
          return false;
    }
    return true;
}

/*
 * Count the CXL fixed memory windows that target this device's pxb-cxl and
 * report the matched window's base, size and target count. Match on the target
 * names: cxl_fmws_link_targets() resolves target_hbs[] only at machine_done,
 * which may run after this, so the resolved pointers can still be NULL here.
 */
static int vfio_cxl_match_fmws(PXBCXLDev *pxb, hwaddr *base, uint64_t *size,
                               int *nwindows, int *ntargets)
{
    GSList *list = cxl_fmws_get_all_sorted();
    GSList *iter;
    int matches = 0;

    *nwindows = g_slist_length(list);
    *base = 0;
    *size = 0;
    *ntargets = 0;

    for (iter = list; iter; iter = iter->next) {
        CXLFixedWindow *fw = CXL_FMW(iter->data);
        int i;

        for (i = 0; i < fw->num_targets; i++) {
            bool ambiguous = false;
            Object *t = object_resolve_path_type(fw->targets[i],
                                                 TYPE_PXB_CXL_DEV, &ambiguous);

            if (t && !ambiguous && PXB_CXL_DEV(t) == pxb) {
                *base = fw->base;
                *size = fw->size;
                *ntargets = fw->num_targets;
                matches++;
                break;
            }
        }
    }
    g_slist_free(list);
    return matches;
}

/*
 * Fix the bounds of the device's memory window once the topology has settled.
 * Exactly one single-target CFMWS, with an assigned base and room for the HDM
 * memory, is required; anything else is a misconfiguration the guest cannot
 * recover from, so reject it rather than guess a window.
 */
static bool vfio_cxl_do_bind_fmws(VFIOPCIDevice *vdev, Error **errp)
{
    VFIOCXL *cxl = &vdev->cxl;
    const char *name = vdev->vbasedev.name;
    int nwindows = 0, ntargets = 0, matches;
    hwaddr base = 0;
    uint64_t size = 0, need;
    PXBCXLDev *pxb;

    pxb = vfio_cxl_find_pxb(vdev, errp);
    if (!pxb) {
        return false;
    }

    if (pcie_count_ds_ports(PCI_HOST_BRIDGE(pxb->cxl_host_bridge)->bus) != 1) {
        error_setg(errp,
                   "vfio-cxl: %s: pxb-cxl not in HDM passthrough mode "
                   "(use a single cxl-rp)", name);
        return false;
    }

    /*
     * Count every present function, not one per slot, and require exactly one
     * endpoint below the root port.
     */
    {
        PCIBus *ep_bus = pci_get_bus(&vdev->parent_obj);
        int slot, fn, nendpoints = 0;

        for (slot = 0; slot < PCI_SLOT_MAX; slot++) {
            for (fn = 0; fn < PCI_FUNC_MAX; fn++) {
                if (ep_bus->devices[PCI_DEVFN(slot, fn)]) {
                    nendpoints++;
                }
            }
        }
        if (nendpoints != 1) {
            error_setg(errp,
                       "vfio-cxl: %s: %d devices below the cxl-rp; a passed "
                       "through CXL endpoint must be alone below its root port",
                       name, nendpoints);
            return false;
        }
    }

    matches = vfio_cxl_match_fmws(pxb, &base, &size, &nwindows, &ntargets);
    if (matches == 1 && ntargets == 1) {
        if (!base) {
            error_setg(errp,
                       "vfio-cxl: %s: matched CFMWS has no base; reduce its "
                       "size or grow the guest PA space", name);
            return false;
        }
        /*
         * QEMU reads the endpoint's HDM size from the kernel region, so the
         * window size is really device information, not a value to make the
         * caller guess. Sizing the CFMWS from the device the way firmware does
         * is not possible here: the window is placed in the guest PA map by
         * cxl_fmws_set_memmap() before this device is realized, so its size is
         * fixed before dpa_size is known. Until a core change can size the
         * window from the device, take the device geometry as the source of
         * truth: reject a window too small to hold the endpoint, and warn when
         * it is larger than needed, since the padding becomes guest CEDT that
         * migration has to preserve.
         */
        need = ROUND_UP(cxl->dpa_size, 256 * MiB);
        if (size < need) {
            error_setg(errp,
                       "vfio-cxl: %s: CFMWS size 0x%" PRIx64 " cannot hold the "
                       "endpoint; set the cxl-fmw size to 0x%" PRIx64,
                       name, size, need);
            return false;
        }
        if (size > need) {
            warn_report("vfio-cxl: %s: CFMWS size 0x%" PRIx64 " exceeds the "
                        "endpoint's 0x%" PRIx64 "; set the cxl-fmw size to 0x%"
                        PRIx64 " to keep the guest memory map stable across "
                        "migration", name, size, cxl->dpa_size, need);
        }
        cxl->fmws_base = base;

        /* Update DVSEC range1 base in guest config space to match the CFMWS GPA */
        if (cxl->dvsec_offset) {
            PCIDevice *pdev = &vdev->parent_obj;
            uint16_t off;

            off = cxl->dvsec_offset + offsetof(CXLDVSECDevice, range1_base_hi);
            pci_set_long(pdev->config + off, cxl->fmws_base >> 32);
            pci_set_long(vdev->emulated_config_bits + off, ~0);

            off = cxl->dvsec_offset + offsetof(CXLDVSECDevice, range1_base_lo);
            pci_set_long(pdev->config + off, cxl->fmws_base & 0xF0000000);
            pci_set_long(vdev->emulated_config_bits + off, ~0);
        }

        cxl->fmws_size = size;
        return true;
    }

    if (matches == 1) {
        error_setg(errp,
                   "vfio-cxl: %s: its CFMWS interleaves %d targets; use a "
                   "single-target window", name, ntargets);
    } else if (matches > 1) {
        error_setg(errp,
                   "vfio-cxl: %s: pxb-cxl is targeted by %d CFMWS; use one",
                   name, matches);
    } else {
        error_setg(errp,
                   "vfio-cxl: %s: no CFMWS targets this device (%d present)",
                   name, nwindows);
    }
    return false;
}

/*
 * Cold-plug path: the CFMWS windows are placed at machine init done, so the
 * binding can only be validated from this notifier. The VM has not run yet, so
 * a configuration error is fatal to startup. A hotplugged device is validated
 * in realize instead (see vfio_cxl_setup), where the failure fails device_add
 * without taking down the running VM.
 */
static void vfio_cxl_bind_fmws(Notifier *n, void *data)
{
    VFIOCXL *cxl = container_of(n, VFIOCXL, machine_done);
    VFIOPCIDevice *vdev = container_of(cxl, VFIOPCIDevice, cxl);
    Error *err = NULL;

    if (!vfio_cxl_do_bind_fmws(vdev, &err)) {
        error_report_err(err);
        exit(1);
    }
}

/*
 * HDM decoder registers, relative to the trapped decoder block. The block holds
 * the HDM Decoder Capability register followed by one register set per decoder,
 * each VFIO_CXL_HDM_DECODER_STRIDE apart, indexed by decoder.
 */
#define VFIO_CXL_HDM_CAP                  0x00
#define VFIO_CXL_HDM_DECODER_STRIDE       0x20
#define VFIO_CXL_HDM_DECODER_BASE_LOW(n) \
    (0x10 + (n) * VFIO_CXL_HDM_DECODER_STRIDE)
#define VFIO_CXL_HDM_DECODER_BASE_HIGH(n) \
    (0x14 + (n) * VFIO_CXL_HDM_DECODER_STRIDE)
#define VFIO_CXL_HDM_DECODER_CTRL(n) \
    (0x20 + (n) * VFIO_CXL_HDM_DECODER_STRIDE)
#define VFIO_CXL_HDM_CTRL_COMMITTED       (1 << 10)
#define VFIO_CXL_HDM_BASE_LOW_MASK        0xf0000000U

static void vfio_cxl_unmap_mem(VFIOPCIDevice *vdev)
{
    VFIOCXL *cxl = &vdev->cxl;

    if (!cxl->dpa_mapped) {
        return;
    }
    memory_region_del_subregion(get_system_memory(), cxl->mem_region.mem);
    cxl->dpa_mapped = false;
    cxl->mapped_base = 0;
}

/*
 * The HDM Decoder Capability register encodes the decoder count in its low
 * nibble (CXL r3.1 8.2.4.20.1, encodings 0h..Ch for 1..32). Decode it with the
 * shared cxl_decoder_count_dec() helper so the commit handler walks every
 * decoder rather than assuming decoder 0. An unreadable register or a reserved
 * encoding (which the helper decodes to 0) is treated as a single decoder.
 */
static unsigned vfio_cxl_decoder_count(VFIOPCIDevice *vdev)
{
    off_t off = vdev->cxl.comp_regs_region.fd_offset;
    uint32_t cap = 0;
    int count;

    if (pread(vdev->vbasedev.fd, &cap, 4, off + VFIO_CXL_HDM_CAP) != 4) {
        return 1;
    }
    count = cxl_decoder_count_dec(le32_to_cpu(cap) & 0xf);
    return count > 0 ? count : 1;
}

/*
 * The guest committed or tore down an endpoint decoder. Walk each decoder in
 * the trapped HDM block and (un)map the HDM memory at the CFMWS window base,
 * not the base the guest programmed (see vfio_cxl_comp_regs_read). This
 * generation commits one non-interleaved decoder, so the walk stops at the
 * first committed decoder.
 */
static void vfio_cxl_decoder_changed(VFIOPCIDevice *vdev)
{
    VFIOCXL *cxl = &vdev->cxl;
    VFIODevice *vbasedev = &vdev->vbasedev;
    off_t off = cxl->comp_regs_region.fd_offset;
    unsigned n, count = vfio_cxl_decoder_count(vdev);

    for (n = 0; n < count; n++) {
        uint32_t ctrl = 0;

        if (pread(vbasedev->fd, &ctrl, 4,
                  off + VFIO_CXL_HDM_DECODER_CTRL(n)) != 4) {
            return;
        }
        if (!(le32_to_cpu(ctrl) & VFIO_CXL_HDM_CTRL_COMMITTED)) {
            continue;
        }

        /*
         * QEMU always maps at the device's CFMWS base and presents that base
         * back to the guest, so a decoder the guest committed at any other base
         * would leave the guest's view and the actual mapping diverged. Reject
         * it rather than silently relocate. A firmware-committed decoder the
         * guest never reprogrammed (guest_base_written == false) keeps the
         * CFMWS base.
         */
        if (cxl->guest_base_written) {
            hwaddr guest_base = ((hwaddr)cxl->guest_base_hi << 32) |
                                cxl->guest_base_lo;

            if (guest_base != cxl->fmws_base) {
                warn_report("vfio-cxl: %s: guest committed decoder %u at 0x%"
                            HWADDR_PRIx ", not the CFMWS base 0x%" HWADDR_PRIx
                            "; not mapping", vbasedev->name, n, guest_base,
                            cxl->fmws_base);
                vfio_cxl_unmap_mem(vdev);
                return;
            }
        }

        if (cxl->dpa_mapped && cxl->mapped_base == cxl->fmws_base) {
            return;
        }
        /*
         * Overlap the CFMWS window MemoryRegion the CXL host bridge already
         * maps at this base, at a higher priority, so precedence is defined by
         * priority rather than subregion insertion order.
         */
        memory_region_transaction_begin();
        vfio_cxl_unmap_mem(vdev);
        memory_region_add_subregion_overlap(get_system_memory(),
                                            cxl->fmws_base,
                                            cxl->mem_region.mem, 1);
        memory_region_transaction_commit();
        cxl->mapped_base = cxl->fmws_base;
        cxl->dpa_mapped = true;
        return;
    }

    /* No committed decoder in the block: tear down any existing mapping. */
    vfio_cxl_unmap_mem(vdev);
}

static uint64_t vfio_cxl_comp_regs_read(void *opaque, hwaddr addr,
                                        unsigned size)
{
    VFIORegion *region = opaque;
    VFIODevice *vbasedev = region->vbasedev;
    VFIOPCIDevice *vdev =
        container_of(region, VFIOPCIDevice, cxl.comp_regs_region);
    VFIOCXL *cxl = &vdev->cxl;
    uint32_t val = 0xffffffff;

    if (pread(vbasedev->fd, &val, size, region->fd_offset + addr) != size) {
        error_report("vfio-cxl: %s: HDM decoder read at 0x%" HWADDR_PRIx
                     " failed", vbasedev->name, addr);
    }
    val = le32_to_cpu(val);

    /*
     * The kernel shadow holds the host physical base for a firmware-committed
     * decoder. Never expose that to the guest: present the guest physical base
     * QEMU maps the HDM memory at (the device's CFMWS window). Any decoder's
     * base registers are virtualized; ctrl, size and the capability header pass
     * through. The base registers repeat every VFIO_CXL_HDM_DECODER_STRIDE.
     */
    if (addr >= VFIO_CXL_HDM_DECODER_BASE_LOW(0) &&
        (addr - VFIO_CXL_HDM_DECODER_BASE_LOW(0)) %
                VFIO_CXL_HDM_DECODER_STRIDE == 0) {
        val = (val & ~VFIO_CXL_HDM_BASE_LOW_MASK) |
              ((uint32_t)cxl->fmws_base & VFIO_CXL_HDM_BASE_LOW_MASK);
    } else if (addr >= VFIO_CXL_HDM_DECODER_BASE_HIGH(0) &&
               (addr - VFIO_CXL_HDM_DECODER_BASE_HIGH(0)) %
                       VFIO_CXL_HDM_DECODER_STRIDE == 0) {
        val = (uint32_t)(cxl->fmws_base >> 32);
    }

    return val;
}

static void vfio_cxl_comp_regs_write(void *opaque, hwaddr addr, uint64_t data,
                                     unsigned size)
{
    VFIORegion *region = opaque;
    VFIODevice *vbasedev = region->vbasedev;
    VFIOPCIDevice *vdev =
        container_of(region, VFIOPCIDevice, cxl.comp_regs_region);
    uint32_t val = cpu_to_le32((uint32_t)data);

    if (pwrite(vbasedev->fd, &val, size, region->fd_offset + addr) != size) {
        error_report("vfio-cxl: %s: HDM decoder write at 0x%" HWADDR_PRIx
                     " failed", vbasedev->name, addr);
        return;
    }

    /*
     * Record the base the guest programs into a decoder so the commit handler
     * can reject a base other than the device's CFMWS window. The base low
     * register carries HPA bits [31:28]; the high register carries [63:32].
     */
    if (addr >= VFIO_CXL_HDM_DECODER_BASE_LOW(0) &&
        (addr - VFIO_CXL_HDM_DECODER_BASE_LOW(0)) %
                VFIO_CXL_HDM_DECODER_STRIDE == 0) {
        vdev->cxl.guest_base_lo = (uint32_t)data & VFIO_CXL_HDM_BASE_LOW_MASK;
        vdev->cxl.guest_base_written = true;
    } else if (addr >= VFIO_CXL_HDM_DECODER_BASE_HIGH(0) &&
               (addr - VFIO_CXL_HDM_DECODER_BASE_HIGH(0)) %
                       VFIO_CXL_HDM_DECODER_STRIDE == 0) {
        vdev->cxl.guest_base_hi = (uint32_t)data;
        vdev->cxl.guest_base_written = true;
    }

    /*
     * The kernel runs the lock-on-commit FSM in the write above, so the
     * committed state is settled by now; a control write on any decoder can
     * change the mapping.
     */
    if (addr >= VFIO_CXL_HDM_DECODER_CTRL(0) &&
        (addr - VFIO_CXL_HDM_DECODER_CTRL(0)) %
        VFIO_CXL_HDM_DECODER_STRIDE == 0) {
        vfio_cxl_decoder_changed(vdev);
    }
}

static const MemoryRegionOps vfio_cxl_comp_regs_ops = {
    .read = vfio_cxl_comp_regs_read,
    .write = vfio_cxl_comp_regs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * Locate the CXL Device DVSEC (CXL r3.1 8.1.3) in config space. The guest
 * triggers a CXL reset by writing its ctrl2 register; QEMU rescans the decoder
 * after that write so the HDM mapping is restored (see vfio_pci_write_config).
 * Returns the DVSEC config offset, or 0 if the device does not expose it.
 */
static uint16_t vfio_cxl_find_device_dvsec(PCIDevice *pdev)
{
    uint16_t offset;

    for (offset = PCI_CONFIG_SPACE_SIZE; offset;
         offset = PCI_EXT_CAP_NEXT(pci_get_long(pdev->config + offset))) {
        uint32_t hdr = pci_get_long(pdev->config + offset);

        if (PCI_EXT_CAP_ID(hdr) == PCI_EXT_CAP_ID_DVSEC &&
            (pci_get_long(pdev->config + offset + PCI_DVSEC_HEADER1) & 0xffff)
                == CXL_VENDOR_ID &&
            pci_get_word(pdev->config + offset + PCI_DVSEC_HEADER2)
                == PCIE_CXL_DEVICE_DVSEC) {
            return offset;
        }
    }

    return 0;
}

/*
 * Learn the CXL geometry the kernel reports: the HPA-backed HDM memory region
 * and the trapped HDM decoder block (which BAR carries it and at what offset).
 * A non-CXL device leaves cxl.enabled false and takes no CXL paths.
 */
static bool vfio_cxl_setup(VFIOPCIDevice *vdev, Error **errp)
{
    VFIODevice *vbasedev = &vdev->vbasedev;
    VFIOCXL *cxl = &vdev->cxl;
    struct vfio_region_info *mem_info = NULL, *comp_info = NULL;
    struct vfio_region_info_cap_cxl_comp_regs *cap;
    struct vfio_info_cap_header *hdr;

    if (!(vbasedev->flags & VFIO_DEVICE_FLAGS_CXL)) {
        return true;
    }

    if (vfio_device_get_region_info_type(vbasedev,
                                         VFIO_REGION_TYPE_PCI_VENDOR_TYPE |
                                         CXL_VENDOR_ID,
                                         VFIO_REGION_SUBTYPE_CXL_MEM,
                                         &mem_info)) {
        error_setg(errp, "vfio-cxl: %s: CXL memory region not found",
                   vbasedev->name);
        return false;
    }

    if (vfio_device_get_region_info_type(vbasedev,
                                         VFIO_REGION_TYPE_PCI_VENDOR_TYPE |
                                         CXL_VENDOR_ID,
                                         VFIO_REGION_SUBTYPE_CXL_COMP_REGS,
                                         &comp_info)) {
        error_setg(errp,
                   "vfio-cxl: %s: CXL component-register region not found",
                   vbasedev->name);
        return false;
    }

    hdr = vfio_get_region_info_cap(comp_info,
                                   VFIO_REGION_INFO_CAP_CXL_COMP_REGS);
    if (!hdr) {
        error_setg(errp,
                   "vfio-cxl: %s: component-register geometry not reported",
                   vbasedev->name);
        return false;
    }
    cap = container_of(hdr, struct vfio_region_info_cap_cxl_comp_regs, header);

    cxl->mem_region_index = mem_info->index;
    cxl->comp_regs_region_index = comp_info->index;
    cxl->dpa_size = mem_info->size;
    cxl->comp_bar = cap->bar;
    cxl->hdm_offset = cap->offset;
    cxl->dvsec_offset = vfio_cxl_find_device_dvsec(&vdev->parent_obj);
    cxl->af_offset = pci_find_capability(&vdev->parent_obj, PCI_CAP_ID_AF);

    if (!vfio_cxl_check_topology(vdev, errp)) {
        return false;
    }

    /*
     * The HDM memory is host physical. Set up the region, which installs the
     * fd read/write path, and mmap it for direct guest access; it is added to
     * the guest address space only once the guest commits its endpoint decoder.
     */
    if (vfio_region_setup(OBJECT(vdev), vbasedev, &cxl->mem_region,
                          cxl->mem_region_index, "cxl-mem", errp)) {
        return false;
    }
    if (vfio_region_mmap(&cxl->mem_region, true)) {
        /*
         * Without mmap the region falls back to the kernel's fd read/write
         * path, which works but traps every access. Warn rather than fail.
         */
        warn_report("vfio-cxl: %s: failed to mmap the HDM memory region; "
                    "performance may be slow", vbasedev->name);
    }

    /*
     * Trap the HDM decoder block: overlay it, priority 1, over the directly
     * mapped component BAR, so guest decoder accesses reach the kernel FSM and
     * the commit becomes visible to QEMU.
     */
    if (!vdev->bars[cxl->comp_bar].mr) {
        error_setg(errp, "vfio-cxl: %s: component BAR %u is not present",
                   vbasedev->name, cxl->comp_bar);
        goto err;
    }
    if (vfio_region_setup_with_ops(OBJECT(vdev), vbasedev,
                                   &cxl->comp_regs_region,
                                   cxl->comp_regs_region_index, "cxl-comp-regs",
                                   &vfio_cxl_comp_regs_ops, errp)) {
        goto err;
    }
    memory_region_add_subregion_overlap(vdev->bars[cxl->comp_bar].mr,
                                        cxl->hdm_offset,
                                        cxl->comp_regs_region.mem, 1);

    if (DEVICE(vdev)->hotplugged) {
        /*
         * The machine is already up, so the CFMWS windows are placed and the
         * binding can be validated now. Report a failure through errp so a bad
         * device_add fails cleanly instead of aborting the running VM.
         */
        if (!vfio_cxl_do_bind_fmws(vdev, errp)) {
            goto err;
        }
    } else {
        cxl->machine_done.notify = vfio_cxl_bind_fmws;
        qemu_add_machine_init_done_notifier(&cxl->machine_done);
    }

    cxl->enabled = true;

    return true;

err:
    vfio_cxl_teardown(vdev);
    return false;
}

static void vfio_cxl_teardown(VFIOPCIDevice *vdev)
{
    VFIOCXL *cxl = &vdev->cxl;

    if (!cxl->enabled) {
        return;
    }

    if (cxl->comp_regs_region.mem) {
        if (vdev->bars[cxl->comp_bar].mr) {
            memory_region_del_subregion(vdev->bars[cxl->comp_bar].mr,
                                        cxl->comp_regs_region.mem);
        }
        vfio_region_exit(&cxl->comp_regs_region);
        vfio_region_finalize(&cxl->comp_regs_region);
    }

    vfio_cxl_unmap_mem(vdev);

    if (cxl->mem_region.mem) {
        vfio_region_exit(&cxl->mem_region);
        vfio_region_finalize(&cxl->mem_region);
    }

    if (cxl->machine_done.notify) {
        qemu_remove_machine_init_done_notifier(&cxl->machine_done);
        cxl->machine_done.notify = NULL;
    }
}

static void vfio_pci_realize(PCIDevice *pdev, Error **errp)
{
    ERRP_GUARD();
    VFIOPCIDevice *vdev = VFIO_PCI_DEVICE(pdev);
    VFIODevice *vbasedev = &vdev->vbasedev;
    int i;
    char uuid[UUID_STR_LEN];
    g_autofree char *name = NULL;

    if (vbasedev->fd < 0 && !vbasedev->sysfsdev) {
        if (!(~vdev->host.domain || ~vdev->host.bus ||
              ~vdev->host.slot || ~vdev->host.function)) {
            error_setg(errp, "No provided host device");
            error_append_hint(errp, "Use -device vfio-pci,host=DDDD:BB:DD.F "
                              "or -device vfio-pci,fd=DEVICE_FD "
                              "or -device vfio-pci,sysfsdev=PATH_TO_DEVICE\n");
            return;
        }
        vbasedev->sysfsdev =
            g_strdup_printf("/sys/bus/pci/devices/%04x:%02x:%02x.%01x",
                            vdev->host.domain, vdev->host.bus,
                            vdev->host.slot, vdev->host.function);
    }

    if (!vfio_device_get_name(vbasedev, errp)) {
        return;
    }

    /*
     * Mediated devices *might* operate compatibly with discarding of RAM, but
     * we cannot know for certain, it depends on whether the mdev vendor driver
     * stays in sync with the active working set of the guest driver.  Prevent
     * the x-balloon-allowed option unless this is minimally an mdev device.
     */
    vbasedev->mdev = vfio_device_is_mdev(vbasedev);

    trace_vfio_mdev(vbasedev->name, vbasedev->mdev);

    if (vbasedev->ram_block_discard_allowed && !vbasedev->mdev) {
        error_setg(errp, "x-balloon-allowed only potentially compatible "
                   "with mdev devices");
        goto error;
    }

    if (!qemu_uuid_is_null(&vdev->vf_token)) {
        qemu_uuid_unparse(&vdev->vf_token, uuid);
        name = g_strdup_printf("%s vf_token=%s", vbasedev->name, uuid);
    } else {
        name = g_strdup(vbasedev->name);
    }

    if (!vfio_device_attach(name, vbasedev,
                            pci_device_iommu_address_space(pdev), errp)) {
        goto error;
    }

    if (!vfio_pci_populate_device(vdev, errp)) {
        goto error;
    }

    if (!vfio_pci_config_setup(vdev, errp)) {
        goto error;
    }

    if (!vbasedev->mdev &&
        !pci_device_set_iommu_device(pdev, vbasedev->hiod, errp)) {
        error_prepend(errp, "Failed to set vIOMMU: ");
        goto out_teardown;
    }

    if (!vfio_pci_add_capabilities(vdev, errp)) {
        goto out_unset_idev;
    }

    if (!vfio_config_quirk_setup(vdev, errp)) {
        goto out_unset_idev;
    }

    if (vdev->vga) {
        vfio_vga_quirk_setup(vdev);
    }

    for (i = 0; i < PCI_ROM_SLOT; i++) {
        if (vdev->bars[i].size) {
            vfio_bar_quirk_setup(vdev, i);
        }
    }

    if (!vfio_pci_irq_setup(vdev, errp)) {
        goto out_unset_idev;
    }

    if (vdev->display != ON_OFF_AUTO_OFF) {
        if (!vfio_display_probe(vdev, errp)) {
            goto out_deregister;
        }
    }
    if (vdev->enable_ramfb && vdev->dpy == NULL) {
        error_setg(errp, "ramfb=on requires display=on");
        goto out_deregister;
    }
    if (vdev->display_xres || vdev->display_yres) {
        if (vdev->dpy == NULL) {
            error_setg(errp, "xres and yres properties require display=on");
            goto out_deregister;
        }
        if (vdev->dpy->edid_regs == NULL) {
            error_setg(errp, "xres and yres properties need edid support");
            goto out_deregister;
        }
    }

    if (vdev->ramfb_migrate == ON_OFF_AUTO_ON && !vdev->enable_ramfb) {
        warn_report("x-ramfb-migrate=on but ramfb=off. "
                    "Forcing x-ramfb-migrate to off.");
        vdev->ramfb_migrate = ON_OFF_AUTO_OFF;
    }
    if (vbasedev->enable_migration == ON_OFF_AUTO_OFF) {
        if (vdev->ramfb_migrate == ON_OFF_AUTO_AUTO) {
            vdev->ramfb_migrate = ON_OFF_AUTO_OFF;
        } else if (vdev->ramfb_migrate == ON_OFF_AUTO_ON) {
            error_setg(errp, "x-ramfb-migrate requires enable-migration");
            goto out_deregister;
        }
    }

    if (!pdev->failover_pair_id) {
        if (!vfio_migration_realize(vbasedev, errp)) {
            goto out_deregister;
        }
    }

    if (!vfio_cxl_setup(vdev, errp)) {
        /*
         * vfio_migration_realize() above installed a migration blocker in auto
         * mode (generic vfio-pci exposes no migration ops). out_deregister does
         * not remove it, so a rejected CXL setup would leave VM migration
         * blocked until QEMU restarts. Drop it here, under the same
         * failover-pair condition used to install it.
         */
        if (!pdev->failover_pair_id) {
            vfio_migration_exit(vbasedev);
        }
        goto out_deregister;
    }

    vfio_pci_register_err_notifier(vdev);
    vfio_pci_register_req_notifier(vdev);
    vfio_setup_resetfn_quirk(vdev);
    vfio_cpr_pci_register_device(vdev);

    return;

out_deregister:
    vfio_display_exit(vdev);
    if (vdev->interrupt == VFIO_INT_INTx) {
        vfio_pci_intx_disable(vdev);
    }
    pci_device_set_intx_routing_notifier(pdev, NULL);
    if (vdev->irqchip_change_notifier.notify) {
        kvm_irqchip_remove_change_notifier(&vdev->irqchip_change_notifier);
    }
    if (vdev->intx.mmap_timer) {
        timer_free(vdev->intx.mmap_timer);
    }
out_unset_idev:
    if (!vbasedev->mdev) {
        pci_device_unset_iommu_device(pdev);
    }
out_teardown:
    vfio_pci_teardown_msi(vdev);
    vfio_pci_bars_exit(vdev);
error:
    error_prepend(errp, VFIO_MSG_PREFIX, vbasedev->name);
}

static void vfio_pci_finalize(Object *obj)
{
    VFIOPCIDevice *vdev = VFIO_PCI_DEVICE(obj);

    vfio_pci_put_device(vdev);
}

static void vfio_exitfn(PCIDevice *pdev)
{
    VFIOPCIDevice *vdev = VFIO_PCI_DEVICE(pdev);
    VFIODevice *vbasedev = &vdev->vbasedev;

    vfio_display_exit(vdev);
    vfio_pci_unregister_req_notifier(vdev);
    vfio_pci_unregister_err_notifier(vdev);
    pci_device_set_intx_routing_notifier(pdev, NULL);
    if (vdev->irqchip_change_notifier.notify) {
        kvm_irqchip_remove_change_notifier(&vdev->irqchip_change_notifier);
    }
    vfio_pci_irq_disable(vdev);
    if (vdev->intx.mmap_timer) {
        timer_free(vdev->intx.mmap_timer);
    }
    vfio_pci_teardown_msi(vdev);
    vfio_pci_cap_disable_rp_atomics(vdev);
    vfio_pci_bars_exit(vdev);
    /*
     * The committed HDM overlay is a subregion of system memory owned by this
     * device, so it holds a reference that would keep the object alive past
     * unrealize and block instance_finalize (where vfio_cxl_teardown otherwise
     * runs). Drop it here; the call is idempotent for a device that never
     * mapped or is not CXL.
     */
    vfio_cxl_unmap_mem(vdev);
    vfio_migration_exit(vbasedev);
    if (!vbasedev->mdev) {
        pci_device_unset_iommu_device(pdev);
    }
}

static void vfio_pci_reset_hold(Object *obj, ResetType type)
{
    VFIOPCIDevice *vdev = VFIO_PCI_DEVICE(obj);

    /* Do not reset the device during qemu_system_reset prior to cpr load */
    if (cpr_is_incoming()) {
        return;
    }

    trace_vfio_pci_reset(vdev->vbasedev.name);

    vfio_pci_pre_reset(vdev);

    if (vdev->display != ON_OFF_AUTO_OFF) {
        vfio_display_reset(vdev);
    }

    if (vdev->resetfn && !vdev->resetfn(vdev)) {
        goto post_reset;
    }

    if (vdev->vbasedev.reset_works &&
        (vdev->has_flr || !vdev->has_pm_reset) &&
        !ioctl(vdev->vbasedev.fd, VFIO_DEVICE_RESET)) {
        trace_vfio_pci_reset_flr(vdev->vbasedev.name);
        goto post_reset;
    }

    /* See if we can do our own bus reset */
    if (!vfio_pci_hot_reset_one(vdev)) {
        goto post_reset;
    }

    /* If nothing else works and the device supports PM reset, use it */
    if (vdev->vbasedev.reset_works && vdev->has_pm_reset &&
        !ioctl(vdev->vbasedev.fd, VFIO_DEVICE_RESET)) {
        trace_vfio_pci_reset_pm(vdev->vbasedev.name);
        goto post_reset;
    }

post_reset:
    vfio_pci_post_reset(vdev);
}

static void vfio_pci_reset_exit(Object *obj, ResetType type)
{
    VFIOPCIDevice *vdev = VFIO_PCI_DEVICE(obj);

    if (!vdev->no_nvidia_fsp_wait && !cpr_is_incoming() &&
        vfio_is_base_display(vdev)) {
        vfio_pci_gb202_wait_ready(vdev);
    }
}

static void vfio_pci_init(Object *obj)
{
    PCIDevice *pci_dev = PCI_DEVICE(obj);
    VFIOPCIDevice *vdev = VFIO_PCI_DEVICE(obj);
    VFIODevice *vbasedev = &vdev->vbasedev;

    device_add_bootindex_property(obj, &vdev->bootindex,
                                  "bootindex", NULL,
                                  &pci_dev->qdev);
    vdev->host.domain = ~0U;
    vdev->host.bus = ~0U;
    vdev->host.slot = ~0U;
    vdev->host.function = ~0U;

    vfio_device_init(vbasedev, VFIO_DEVICE_TYPE_PCI, &vfio_pci_ops,
                     DEVICE(vdev), false);

    vdev->nv_gpudirect_clique = 0xFF;

    /* QEMU_PCI_CAP_EXPRESS initialization does not depend on QEMU command
     * line, therefore, no need to wait to realize like other devices */
    pci_dev->cap_present |= QEMU_PCI_CAP_EXPRESS;

    /*
     * A device that is resuming for cpr is already configured, so do not
     * reset it during qemu_system_reset prior to cpr load, else interrupts
     * may be lost.
     */
    pci_dev->cap_present |= QEMU_PCI_SKIP_RESET_ON_CPR;
}

static void vfio_pci_device_class_init(ObjectClass *klass, const void *data)
{
    VFIOPCIDeviceClass *vpc = VFIO_PCI_DEVICE_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *pdc = PCI_DEVICE_CLASS(klass);

    /* Derived classes inherit this field as a copy */
    vpc->vm_state_change_sync = g_new0(VFIOVMStateChangeSync *, 1);

    dc->desc = "VFIO PCI base device";
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
    pdc->exit = vfio_exitfn;
    pdc->config_read = vfio_pci_read_config;
    pdc->config_write = vfio_pci_write_config;
}

static const TypeInfo vfio_pci_device_info = {
    .name = TYPE_VFIO_PCI_DEVICE,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(VFIOPCIDevice),
    .class_size = sizeof(VFIOPCIDeviceClass),
    .abstract = true,
    .class_init = vfio_pci_device_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_PCIE_DEVICE },
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { }
    },
};

static PropertyInfo vfio_pci_migration_multifd_transfer_prop;

static const Property vfio_pci_properties[] = {
    DEFINE_PROP_PCI_HOST_DEVADDR("host", VFIOPCIDevice, host),
    DEFINE_PROP_UUID_NODEFAULT("vf-token", VFIOPCIDevice, vf_token),
    DEFINE_PROP_STRING("sysfsdev", VFIOPCIDevice, vbasedev.sysfsdev),
    DEFINE_PROP_ON_OFF_AUTO("x-pre-copy-dirty-page-tracking", VFIOPCIDevice,
                            vbasedev.pre_copy_dirty_page_tracking,
                            ON_OFF_AUTO_ON),
    DEFINE_PROP_ON_OFF_AUTO("x-device-dirty-page-tracking", VFIOPCIDevice,
                            vbasedev.device_dirty_page_tracking,
                            ON_OFF_AUTO_ON),
    DEFINE_PROP_ON_OFF_AUTO("display", VFIOPCIDevice,
                            display, ON_OFF_AUTO_OFF),
    DEFINE_PROP_UINT32("xres", VFIOPCIDevice, display_xres, 0),
    DEFINE_PROP_UINT32("yres", VFIOPCIDevice, display_yres, 0),
    DEFINE_PROP_UINT32("x-intx-mmap-timeout-ms", VFIOPCIDevice,
                       intx.mmap_timeout, 1100),
    DEFINE_PROP_BIT("x-vga", VFIOPCIDevice, features,
                    VFIO_FEATURE_ENABLE_VGA_BIT, false),
    DEFINE_PROP_BIT("x-req", VFIOPCIDevice, features,
                    VFIO_FEATURE_ENABLE_REQ_BIT, true),
    DEFINE_PROP_BIT("x-igd-opregion", VFIOPCIDevice, features,
                    VFIO_FEATURE_ENABLE_IGD_OPREGION_BIT, true),
    DEFINE_PROP_BIT("x-igd-lpc", VFIOPCIDevice, features,
                    VFIO_FEATURE_ENABLE_IGD_LPC_BIT, false),
    DEFINE_PROP_ON_OFF_AUTO("x-igd-legacy-mode", VFIOPCIDevice,
                            igd_legacy_mode, ON_OFF_AUTO_AUTO),
    DEFINE_PROP_ON_OFF_AUTO("enable-migration", VFIOPCIDevice,
                            vbasedev.enable_migration, ON_OFF_AUTO_AUTO),
    DEFINE_PROP("x-migration-multifd-transfer", VFIOPCIDevice,
                vbasedev.migration_multifd_transfer,
                vfio_pci_migration_multifd_transfer_prop, OnOffAuto,
                .set_default = true, .defval.i = ON_OFF_AUTO_AUTO),
    DEFINE_PROP_ON_OFF_AUTO("x-migration-load-config-after-iter", VFIOPCIDevice,
                            vbasedev.migration_load_config_after_iter,
                            ON_OFF_AUTO_AUTO),
    DEFINE_PROP_SIZE("x-migration-max-queued-buffers-size", VFIOPCIDevice,
                     vbasedev.migration_max_queued_buffers_size, UINT64_MAX),
    DEFINE_PROP_BOOL("x-migration-parallel-states", VFIOPCIDevice,
                     vbasedev.migration_parallel_states, true),
    DEFINE_PROP_BOOL("migration-events", VFIOPCIDevice,
                     vbasedev.migration_events, false),
    DEFINE_PROP_BOOL("x-no-mmap", VFIOPCIDevice, vbasedev.no_mmap, false),
    DEFINE_PROP_BOOL("x-no-nvidia-fsp-wait", VFIOPCIDevice,
                     no_nvidia_fsp_wait, false),
    DEFINE_PROP_BOOL("x-balloon-allowed", VFIOPCIDevice,
                     vbasedev.ram_block_discard_allowed, false),
    DEFINE_PROP_BOOL("x-no-kvm-intx", VFIOPCIDevice, no_kvm_intx, false),
    DEFINE_PROP_BOOL("x-no-kvm-msi", VFIOPCIDevice, no_kvm_msi, false),
    DEFINE_PROP_BOOL("x-no-kvm-msix", VFIOPCIDevice, no_kvm_msix, false),
    DEFINE_PROP_BOOL("x-no-geforce-quirks", VFIOPCIDevice,
                     no_geforce_quirks, false),
    DEFINE_PROP_BOOL("x-no-kvm-ioeventfd", VFIOPCIDevice, no_kvm_ioeventfd,
                     false),
    DEFINE_PROP_BOOL("x-no-vfio-ioeventfd", VFIOPCIDevice, no_vfio_ioeventfd,
                     false),
    DEFINE_PROP_UINT32("x-pci-vendor-id", VFIOPCIDevice, vendor_id, PCI_ANY_ID),
    DEFINE_PROP_UINT32("x-pci-device-id", VFIOPCIDevice, device_id, PCI_ANY_ID),
    DEFINE_PROP_UINT32("x-pci-sub-vendor-id", VFIOPCIDevice,
                       sub_vendor_id, PCI_ANY_ID),
    DEFINE_PROP_UINT32("x-pci-sub-device-id", VFIOPCIDevice,
                       sub_device_id, PCI_ANY_ID),
    DEFINE_PROP_UINT32("x-pci-class-code", VFIOPCIDevice,
                       class_code, PCI_ANY_ID),
    DEFINE_PROP_UINT32("x-igd-gms", VFIOPCIDevice, igd_gms, 0),
    DEFINE_PROP_UNSIGNED_NODEFAULT("x-nv-gpudirect-clique", VFIOPCIDevice,
                                   nv_gpudirect_clique,
                                   qdev_prop_nv_gpudirect_clique, uint8_t),
    DEFINE_PROP_OFF_AUTO_PCIBAR("x-msix-relocation", VFIOPCIDevice, msix_relo,
                                OFF_AUTO_PCIBAR_OFF),
    DEFINE_PROP_LINK("iommufd", VFIOPCIDevice, vbasedev.iommufd,
                     TYPE_IOMMUFD_BACKEND, IOMMUFDBackend *),
    DEFINE_PROP_BOOL("skip-vsc-check", VFIOPCIDevice, skip_vsc_check, true),
    DEFINE_PROP_UINT16("x-vpasid-cap-offset", VFIOPCIDevice,
                       vpasid_cap_offset, 0),
    DEFINE_PROP_ON_OFF_AUTO("ats", VFIOPCIDevice, ats, ON_OFF_AUTO_AUTO),
};

static void vfio_pci_set_fd(Object *obj, const char *str, Error **errp)
{
    VFIOPCIDevice *vdev = VFIO_PCI_DEVICE(obj);
    vfio_device_set_fd(&vdev->vbasedev, str, errp);
}

static void vfio_pci_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *pdc = PCI_DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = vfio_pci_reset_hold;
    rc->phases.exit = vfio_pci_reset_exit;
    device_class_set_props(dc, vfio_pci_properties);
    object_class_property_add_str(klass, "fd", NULL, vfio_pci_set_fd);
    dc->vmsd = &vfio_cpr_pci_vmstate;
    dc->desc = "VFIO-based PCI device assignment";
    pdc->realize = vfio_pci_realize;

    object_class_property_set_description(klass, /* 1.3 */
                                          "host",
                                          "Host PCI address [domain:]<bus:slot.function> of assigned device");
    object_class_property_set_description(klass, /* 1.3 */
                                          "x-intx-mmap-timeout-ms",
                                          "When EOI is not provided by KVM/QEMU, wait time "
                                          "(milliseconds) to re-enable device direct access "
                                          "after INTx (DEBUG)");
    object_class_property_set_description(klass, /* 1.5 */
                                          "x-vga",
                                          "Expose VGA address spaces for device");
    object_class_property_set_description(klass, /* 2.3 */
                                          "x-req",
                                          "Disable device request notification support (DEBUG)");
    object_class_property_set_description(klass, /* 2.4 and 2.5 */
                                          "x-no-mmap",
                                          "Disable MMAP for device. Allows to trace MMIO "
                                          "accesses (DEBUG)");
    object_class_property_set_description(klass, /* 2.5 */
                                          "x-no-kvm-intx",
                                          "Disable direct VFIO->KVM INTx injection. Allows to "
                                          "trace INTx interrupts (DEBUG)");
    object_class_property_set_description(klass, /* 2.5 */
                                          "x-no-kvm-msi",
                                          "Disable direct VFIO->KVM MSI injection. Allows to "
                                          "trace MSI interrupts (DEBUG)");
    object_class_property_set_description(klass, /* 2.5 */
                                          "x-no-kvm-msix",
                                          "Disable direct VFIO->KVM MSIx injection. Allows to "
                                          "trace MSIx interrupts (DEBUG)");
    object_class_property_set_description(klass, /* 2.5 */
                                          "x-pci-vendor-id",
                                          "Override PCI Vendor ID with provided value (DEBUG)");
    object_class_property_set_description(klass, /* 2.5 */
                                          "x-pci-device-id",
                                          "Override PCI device ID with provided value (DEBUG)");
    object_class_property_set_description(klass, /* 2.5 */
                                          "x-pci-sub-vendor-id",
                                          "Override PCI Subsystem Vendor ID with provided value "
                                          "(DEBUG)");
    object_class_property_set_description(klass, /* 2.5 */
                                          "x-pci-sub-device-id",
                                          "Override PCI Subsystem Device ID with provided value "
                                          "(DEBUG)");
    object_class_property_set_description(klass, /* 2.6 */
                                          "sysfsdev",
                                          "Host sysfs path of assigned device");
    object_class_property_set_description(klass, /* 2.7 */
                                          "x-igd-opregion",
                                          "Expose host IGD OpRegion to guest");
    object_class_property_set_description(klass, /* 2.7 (See c4c45e943e51) */
                                          "x-igd-gms",
                                          "Override IGD data stolen memory size (32MiB units)");
    object_class_property_set_description(klass, /* 2.11 */
                                          "x-nv-gpudirect-clique",
                                          "Add NVIDIA GPUDirect capability indicating P2P DMA "
                                          "clique for device [0-15]");
    object_class_property_set_description(klass, /* 2.12 */
                                          "x-no-geforce-quirks",
                                          "Disable GeForce quirks (for NVIDIA Quadro/GRID/Tesla). "
                                          "Improves performance");
    object_class_property_set_description(klass, /* 2.12 */
                                          "display",
                                          "Enable display support for device, ex. vGPU");
    object_class_property_set_description(klass, /* 2.12 */
                                          "x-msix-relocation",
                                          "Specify MSI-X MMIO relocation to the end of specified "
                                          "existing BAR or new BAR to avoid virtualization overhead "
                                          "due to adjacent device registers");
    object_class_property_set_description(klass, /* 3.0 */
                                          "x-no-kvm-ioeventfd",
                                          "Disable registration of ioeventfds with KVM (DEBUG)");
    object_class_property_set_description(klass, /* 3.0 */
                                          "x-no-vfio-ioeventfd",
                                          "Disable linking of KVM ioeventfds to VFIO ioeventfds "
                                          "(DEBUG)");
    object_class_property_set_description(klass, /* 3.1 */
                                          "x-balloon-allowed",
                                          "Override allowing ballooning with device (DEBUG, DANGER)");
    object_class_property_set_description(klass, /* 3.2 */
                                          "xres",
                                          "Set X display resolution the vGPU should use");
    object_class_property_set_description(klass, /* 3.2 */
                                          "yres",
                                          "Set Y display resolution the vGPU should use");
    object_class_property_set_description(klass, /* 5.2 */
                                          "x-pre-copy-dirty-page-tracking",
                                          "Disable dirty pages tracking during iterative phase "
                                          "(DEBUG)");
    object_class_property_set_description(klass, /* 5.2, 8.0 non-experimetal */
                                          "enable-migration",
                                          "Enable device migration. Also requires a host VFIO PCI "
                                          "variant or mdev driver with migration support enabled");
    object_class_property_set_description(klass, /* 8.1 */
                                          "vf-token",
                                          "Specify UUID VF token. Required for VF when PF is owned "
                                          "by another VFIO driver");
    object_class_property_set_description(klass, /* 9.0 */
                                          "iommufd",
                                          "Set host IOMMUFD backend device");
    object_class_property_set_description(klass, /* 9.1 */
                                          "x-device-dirty-page-tracking",
                                          "Disable device dirty page tracking and use "
                                          "container-based dirty page tracking");
    object_class_property_set_description(klass, /* 9.1 */
                                          "migration-events",
                                          "Emit VFIO migration QAPI event when a VFIO device "
                                          "changes its migration state. For management applications");
    object_class_property_set_description(klass, /* 9.1 */
                                          "skip-vsc-check",
                                          "Skip config space check for Vendor Specific Capability. "
                                          "Setting to false will enforce strict checking of VSC content "
                                          "(DEBUG)");
    object_class_property_set_description(klass, /* 10.0 */
                                          "x-migration-multifd-transfer",
                                          "Transfer this device state via "
                                          "multifd channels when live migrating it");
    object_class_property_set_description(klass, /* 10.1 */
                                          "x-migration-load-config-after-iter",
                                          "Start the config load only after "
                                          "all iterables were loaded (during "
                                          "non-iterables loading phase) when "
                                          "doing live migration of device state "
                                          "via multifd channels");
    object_class_property_set_description(klass, /* 10.1 */
                                          "x-migration-max-queued-buffers-size",
                                          "Maximum size of in-flight VFIO "
                                          "device state buffers queued at the "
                                          "destination when doing live "
                                          "migration of device state via "
                                          "multifd channels");
    object_class_property_set_description(klass, /* 11.0 */
                                          "x-vpasid-cap-offset",
                                          "PCIe extended configuration space offset at which to place a "
                                          "synthetic PASID extended capability when PASID is enabled via "
                                          "a vIOMMU. A value of 0 (default) places the capability at the "
                                          "end of the extended configuration space. The offset must be "
                                          "4-byte aligned and within the PCIe extended configuration space");
    object_class_property_set_description(klass, /* 11.1 */
                                          "ats",
                                          "Control guest visibility of the ATS PCIe extended capability. "
                                          "Valid values are on, off, and auto (default). "
                                          "'off' always masks ATS. "
                                          "'on' requires ATS support for the device and fails realize if the "
                                          "host kernel reports ATS as unavailable for this device. "
                                          "'auto' masks ATS only when the host kernel reports "
                                          "ATS as unavailable");
    object_class_property_set_description(klass, /* 12.0 */
                                          "x-no-nvidia-fsp-wait",
                                          "Disable waiting for NVIDIA GB202 FSP firmware readiness after reset");
}

static const TypeInfo vfio_pci_info = {
    .name = TYPE_VFIO_PCI,
    .parent = TYPE_VFIO_PCI_DEVICE,
    .class_init = vfio_pci_class_init,
    .instance_init = vfio_pci_init,
    .instance_finalize = vfio_pci_finalize,
    .secure = true,
};

static const Property vfio_pci_nohotplug_properties[] = {
    DEFINE_PROP_BOOL("ramfb", VFIOPCIDevice, enable_ramfb, false),
    DEFINE_PROP_BOOL("use-legacy-x86-rom", VFIOPCIDevice,
                     use_legacy_x86_rom, false),
    DEFINE_PROP_ON_OFF_AUTO("x-ramfb-migrate", VFIOPCIDevice, ramfb_migrate,
                            ON_OFF_AUTO_AUTO),
};

static void vfio_pci_nohotplug_class_init(ObjectClass *klass,
                                              const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_props(dc, vfio_pci_nohotplug_properties);
    dc->hotpluggable = false;

    object_class_property_set_description(klass, /* 3.1 */
                                          "ramfb",
                                          "Enable ramfb to provide pre-boot graphics for devices "
                                          "enabling display option");
    object_class_property_set_description(klass, /* 8.2 */
                                          "x-ramfb-migrate",
                                          "Override default migration support for ramfb support "
                                          "(DEBUG)");
    object_class_property_set_description(klass, /* 10.1 */
                                          "use-legacy-x86-rom",
                                          "Controls loading of a legacy VGA BIOS ROM");
}

static const TypeInfo vfio_pci_nohotplug_info = {
    .name = TYPE_VFIO_PCI_NOHOTPLUG,
    .parent = TYPE_VFIO_PCI,
    .instance_size = sizeof(VFIOPCIDevice),
    .class_init = vfio_pci_nohotplug_class_init,
    .secure = true,
};

static void register_vfio_pci_dev_type(void)
{
    /*
     * Ordinary ON_OFF_AUTO property isn't runtime-mutable, but source VM can
     * run for a long time before being migrated so it is desirable to have a
     * fallback mechanism to the old way of transferring VFIO device state if
     * it turns to be necessary.
     * The following makes this type of property have the same mutability level
     * as ordinary migration parameters.
     */
    vfio_pci_migration_multifd_transfer_prop = qdev_prop_on_off_auto;
    vfio_pci_migration_multifd_transfer_prop.realized_set_allowed = true;

    type_register_static(&vfio_pci_device_info);
    type_register_static(&vfio_pci_info);
    type_register_static(&vfio_pci_nohotplug_info);
}

type_init(register_vfio_pci_dev_type)
