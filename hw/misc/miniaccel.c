/*
 * MiniAccel educational PCI device
 *
 * SPDX-License-Identifier: MIT
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/pci/pci.h"
#include "hw/pci/msi.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qom/object.h"

#define TYPE_PCI_MINIACCEL_DEVICE "miniaccel"
typedef struct MiniAccelState MiniAccelState;
DECLARE_INSTANCE_CHECKER(MiniAccelState, MINIACCEL,
                         TYPE_PCI_MINIACCEL_DEVICE)

#define MINIACCEL_VENDOR_ID        0x1afe
#define MINIACCEL_DEVICE_ID        0xacc1
#define MINIACCEL_REVISION         0x01

#define MINIACCEL_BAR0_SIZE        0x1000
#define MINIACCEL_MAGIC            0x4d414343
#define MINIACCEL_VERSION          0x00010000
#define MINIACCEL_CAP_NOP          BIT(0)
#define MINIACCEL_CAP_IRQ          BIT(1)

#define MINIACCEL_REG_MAGIC        0x000
#define MINIACCEL_REG_VERSION      0x004
#define MINIACCEL_REG_CAPS         0x008
#define MINIACCEL_REG_STATUS       0x010
#define MINIACCEL_REG_IRQ_STATUS   0x020
#define MINIACCEL_REG_IRQ_ACK      0x024
#define MINIACCEL_REG_DOORBELL     0x030
#define MINIACCEL_REG_SUBMIT_SEQNO 0x034
#define MINIACCEL_REG_DONE_SEQNO   0x038
#define MINIACCEL_REG_CMD_OPCODE   0x040
#define MINIACCEL_REG_CMD_FLAGS    0x044

#define MINIACCEL_STATUS_BUSY      BIT(0)
#define MINIACCEL_IRQ_DONE         BIT(0)
#define MINIACCEL_CMD_NOP          0
#define MINIACCEL_CMD_F_IRQ        BIT(0)

struct MiniAccelState {
    PCIDevice pdev;
    MemoryRegion mmio;

    QemuThread worker;
    QemuMutex lock;
    QemuCond cond;
    bool stopping;
    bool pending;

    uint32_t status;
    uint32_t irq_status;
    uint32_t submit_seqno;
    uint32_t completed_seqno;
    uint32_t cmd_opcode;
    uint32_t cmd_flags;
};

static void miniaccel_raise_irq(MiniAccelState *s, uint32_t bits)
{
    uint32_t irq_status;

    qemu_mutex_lock(&s->lock);
    s->irq_status |= bits;
    irq_status = s->irq_status;
    qemu_mutex_unlock(&s->lock);

    if (irq_status) {
        if (msi_enabled(&s->pdev)) {
            msi_notify(&s->pdev, 0);
        } else {
            pci_set_irq(&s->pdev, 1);
        }
    }
}

static void miniaccel_lower_irq(MiniAccelState *s, uint32_t bits)
{
    uint32_t irq_status;

    qemu_mutex_lock(&s->lock);
    s->irq_status &= ~bits;
    irq_status = s->irq_status;
    qemu_mutex_unlock(&s->lock);

    if (!irq_status && !msi_enabled(&s->pdev)) {
        pci_set_irq(&s->pdev, 0);
    }
}

static bool miniaccel_valid_access(hwaddr addr, unsigned size)
{
    return size == 4 && !(addr & 0x3) && addr < MINIACCEL_BAR0_SIZE;
}

static uint64_t miniaccel_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    MiniAccelState *s = opaque;
    uint32_t val = ~0U;

    if (!miniaccel_valid_access(addr, size)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "miniaccel: invalid read addr=0x%"HWADDR_PRIx
                      " size=%u\n", addr, size);
        return val;
    }

    qemu_mutex_lock(&s->lock);
    switch (addr) {
    case MINIACCEL_REG_MAGIC:
        val = MINIACCEL_MAGIC;
        break;
    case MINIACCEL_REG_VERSION:
        val = MINIACCEL_VERSION;
        break;
    case MINIACCEL_REG_CAPS:
        val = MINIACCEL_CAP_NOP | MINIACCEL_CAP_IRQ;
        break;
    case MINIACCEL_REG_STATUS:
        val = s->status;
        break;
    case MINIACCEL_REG_IRQ_STATUS:
        val = s->irq_status;
        break;
    case MINIACCEL_REG_SUBMIT_SEQNO:
        val = s->submit_seqno;
        break;
    case MINIACCEL_REG_DONE_SEQNO:
        val = s->completed_seqno;
        break;
    case MINIACCEL_REG_CMD_OPCODE:
        val = s->cmd_opcode;
        break;
    case MINIACCEL_REG_CMD_FLAGS:
        val = s->cmd_flags;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "miniaccel: read from unknown addr=0x%"HWADDR_PRIx"\n",
                      addr);
        break;
    }
    qemu_mutex_unlock(&s->lock);

    return val;
}

static void miniaccel_mmio_write(void *opaque, hwaddr addr, uint64_t val,
                                 unsigned size)
{
    MiniAccelState *s = opaque;

    if (!miniaccel_valid_access(addr, size)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "miniaccel: invalid write addr=0x%"HWADDR_PRIx
                      " size=%u val=0x%"PRIx64"\n", addr, size, val);
        return;
    }

    switch (addr) {
    case MINIACCEL_REG_IRQ_ACK:
        miniaccel_lower_irq(s, val);
        break;
    case MINIACCEL_REG_SUBMIT_SEQNO:
        qemu_mutex_lock(&s->lock);
        s->submit_seqno = val;
        qemu_mutex_unlock(&s->lock);
        break;
    case MINIACCEL_REG_CMD_OPCODE:
        qemu_mutex_lock(&s->lock);
        s->cmd_opcode = val;
        qemu_mutex_unlock(&s->lock);
        break;
    case MINIACCEL_REG_CMD_FLAGS:
        qemu_mutex_lock(&s->lock);
        s->cmd_flags = val;
        qemu_mutex_unlock(&s->lock);
        break;
    case MINIACCEL_REG_DOORBELL:
        qemu_mutex_lock(&s->lock);
        if (s->pending || (s->status & MINIACCEL_STATUS_BUSY)) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "miniaccel: doorbell while busy seq=%u\n",
                          s->submit_seqno);
        } else {
            s->pending = true;
            s->status |= MINIACCEL_STATUS_BUSY;
            qemu_cond_signal(&s->cond);
        }
        qemu_mutex_unlock(&s->lock);
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "miniaccel: write to unknown addr=0x%"HWADDR_PRIx
                      " val=0x%"PRIx64"\n", addr, val);
        break;
    }
}

static const MemoryRegionOps miniaccel_mmio_ops = {
    .read = miniaccel_mmio_read,
    .write = miniaccel_mmio_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void *miniaccel_worker_thread(void *opaque)
{
    MiniAccelState *s = opaque;

    while (true) {
        uint32_t seqno;
        uint32_t opcode;
        uint32_t flags;
        bool raise_irq;

        qemu_mutex_lock(&s->lock);
        while (!s->pending && !s->stopping) {
            qemu_cond_wait(&s->cond, &s->lock);
        }

        if (s->stopping) {
            qemu_mutex_unlock(&s->lock);
            break;
        }

        s->pending = false;
        seqno = s->submit_seqno;
        opcode = s->cmd_opcode;
        flags = s->cmd_flags;
        qemu_mutex_unlock(&s->lock);

        if (opcode != MINIACCEL_CMD_NOP) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "miniaccel: unsupported opcode=%u seq=%u\n",
                          opcode, seqno);
        }

        g_usleep(1000);

        qemu_mutex_lock(&s->lock);
        s->completed_seqno = seqno;
        s->status &= ~MINIACCEL_STATUS_BUSY;
        raise_irq = flags & MINIACCEL_CMD_F_IRQ;
        qemu_mutex_unlock(&s->lock);

        if (raise_irq) {
            bql_lock();
            miniaccel_raise_irq(s, MINIACCEL_IRQ_DONE);
            bql_unlock();
        }
    }

    return NULL;
}

static void pci_miniaccel_realize(PCIDevice *pdev, Error **errp)
{
    MiniAccelState *s = MINIACCEL(pdev);
    uint8_t *pci_conf = pdev->config;

    pci_config_set_interrupt_pin(pci_conf, 1);

    if (msi_init(pdev, 0, 1, true, false, errp)) {
        return;
    }

    qemu_mutex_init(&s->lock);
    qemu_cond_init(&s->cond);
    qemu_thread_create(&s->worker, "miniaccel", miniaccel_worker_thread, s,
                       QEMU_THREAD_JOINABLE);

    memory_region_init_io(&s->mmio, OBJECT(s), &miniaccel_mmio_ops, s,
                          "miniaccel-mmio", MINIACCEL_BAR0_SIZE);
    pci_register_bar(pdev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->mmio);
}

static void pci_miniaccel_uninit(PCIDevice *pdev)
{
    MiniAccelState *s = MINIACCEL(pdev);

    qemu_mutex_lock(&s->lock);
    s->stopping = true;
    qemu_cond_signal(&s->cond);
    qemu_mutex_unlock(&s->lock);
    qemu_thread_join(&s->worker);

    qemu_cond_destroy(&s->cond);
    qemu_mutex_destroy(&s->lock);
    msi_uninit(pdev);
}

static void miniaccel_class_init(ObjectClass *class, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(class);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(class);

    k->realize = pci_miniaccel_realize;
    k->exit = pci_miniaccel_uninit;
    k->vendor_id = MINIACCEL_VENDOR_ID;
    k->device_id = MINIACCEL_DEVICE_ID;
    k->revision = MINIACCEL_REVISION;
    k->class_id = PCI_CLASS_OTHERS;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo miniaccel_types[] = {
    {
        .name          = TYPE_PCI_MINIACCEL_DEVICE,
        .parent        = TYPE_PCI_DEVICE,
        .instance_size = sizeof(MiniAccelState),
        .class_init    = miniaccel_class_init,
        .interfaces    = (const InterfaceInfo[]) {
            { INTERFACE_CONVENTIONAL_PCI_DEVICE },
            { },
        },
    },
};

DEFINE_TYPES(miniaccel_types)
