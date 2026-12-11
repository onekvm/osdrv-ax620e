// SPDX-License-Identifier: GPL-2.0-only
/*
 * The AX630C JPEG encoder is behind its own VCMD engine. Give it a
 * separate char device and allocator so opening or recovering a JPEG
 * stream does not hold or reset the video encoder.
 */
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/sizes.h>

#include "vc8000_driver.h"
#include "vc_drv_log.h"
#include "framebuf_alloc.h"

#undef VENC_DEV_NAME
#define VENC_DEV_NAME "es_jenc"
#undef VENC_DRV_NAME
#define VENC_DRV_NAME "es_jenc_vcmd_drv"
#define VENC_CLASS_NAME "es_jenc_class"

static const struct file_operations jenc_fops;
/* Use the common queue and buffer ABI, with a JPEG-specific wait and close. */
#define register_chrdev(major, name, ops) register_chrdev(major, VENC_DEV_NAME, &jenc_fops)
#define unregister_chrdev(major, name) unregister_chrdev(major, VENC_DEV_NAME)
#define remap_pfn_range vcmd_fb_remap_pfn_range
#include "eswin/vc8000_vcmd_driver.c"
#undef remap_pfn_range
#undef unregister_chrdev
#undef register_chrdev

struct platform_device *venc_pdev;
struct platform_device *venc_pdev_d1;

struct ax630c_jenc {
	struct clk *clk;
	struct reset_control *reset;
	struct mutex ioctl_lock;
	atomic_t opened;
	bool wait_failed;
	bool cached_buffers;
	bool allocated;
	int irq;
	unsigned long initial_rate;
};

static int ax630c_jenc_open(struct inode *inode, struct file *file)
{
	struct ax630c_jenc *jenc = platform_get_drvdata(venc_pdev);
	int ret;

	if (atomic_cmpxchg(&jenc->opened, 0, 1))
		return -EBUSY;
	jenc->wait_failed = false;
	jenc->cached_buffers = false;
	jenc->allocated = false;
	ret = hantrovcmd_open(inode, file);
	if (ret)
		atomic_set(&jenc->opened, 0);
	return ret;
}

static long ax630c_jenc_wait(struct ax630c_jenc *jenc, struct file *file,
			     u16 __user *arg)
{
	struct hantrovcmd_dev *dev = &hantrovcmd_data[0];
	struct cmdbuf_obj *obj;
	bi_list_node *node;
	u32 status;
	u16 id;
	long ret;

	if (get_user(id, arg))
		return -EFAULT;
	if (id >= TOTAL_DISCRETE_CMDBUF_NUM)
		return -EINVAL;
	node = global_cmdbuf_node[id];
	if (!node)
		return -EINVAL;
	obj = node->data;
	if (obj->filp != file || !obj->cmdbuf_data_loaded)
		return -EINVAL;

	ret = wait_event_interruptible_timeout(*dev->wait_queue,
					      check_cmdbuf_irq(dev, obj, &status),
					      msecs_to_jiffies(100));
	if (ret <= 0) {
		/* Preserve imports and output buffers until release resets JENC. */
		jenc->wait_failed = true;
		return ret ? ret : -ETIMEDOUT;
	}
	return put_user((u16)status, arg);
}

static long ax630c_jenc_ioctl(struct file *file, unsigned int cmd,
			      unsigned long arg)
{
	struct ax630c_jenc *jenc = platform_get_drvdata(venc_pdev);
	long ret;

	mutex_lock(&jenc->ioctl_lock);
	if (jenc->wait_failed)
		ret = -EIO;
	else if (cmd == HANTRO_IOCH_WAIT_CMDBUF)
		ret = ax630c_jenc_wait(jenc, file, (u16 __user *)arg);
	else if (cmd == HANTRO_IOCH_CACHE_FRAMEBUF) {
		ret = jenc->allocated ? -EBUSY : 0;
		if (!ret)
			jenc->cached_buffers = true;
	} else if (cmd == HANTRO_IOCH_SYNC_FRAMEBUF) {
		struct framebuf_sync_parameter sync;

		if (!jenc->cached_buffers)
			ret = -EINVAL;
		else if (copy_from_user(&sync, (void __user *)arg, sizeof(sync)))
			ret = -EFAULT;
		else
			ret = vcmd_fb_sync(file, &sync);
	} else {
		ret = hantrovcmd_ioctl(file, cmd, arg);
		if (cmd == HANTRO_IOCH_ALLOC_FRAMEBUF && !ret)
			jenc->allocated = true;
	}
	mutex_unlock(&jenc->ioctl_lock);
	return ret;
}

static int ax630c_jenc_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct ax630c_jenc *jenc = platform_get_drvdata(venc_pdev);
	int ret = -ENOENT;

	mutex_lock(&jenc->ioctl_lock);
	if (jenc->cached_buffers)
		ret = vcmd_fb_mmap_cached(vma);
	if (ret == -ENOENT)
		ret = hantrovcmd_mmap(file, vma);
	mutex_unlock(&jenc->ioctl_lock);
	return ret;
}

static bool ax630c_jenc_has_pending(struct file *file)
{
	struct hantrovcmd_dev *dev = &hantrovcmd_data[0];
	bi_list_node *node;
	unsigned long flags;
	bool pending = false;

	spin_lock_irqsave(dev->spinlock, flags);
	for (node = dev->list_manager.head; node; node = node->next) {
		struct cmdbuf_obj *obj = node->data;

		if (obj->filp == file && !obj->cmdbuf_run_done) {
			pending = true;
			break;
		}
	}
	spin_unlock_irqrestore(dev->spinlock, flags);
	return pending;
}

static int ax630c_jenc_release(struct inode *inode, struct file *file)
{
	struct ax630c_jenc *jenc = platform_get_drvdata(venc_pdev);
	int ret;

	if (ax630c_jenc_has_pending(file)) {
		struct hantrovcmd_dev *dev = &hantrovcmd_data[0];
		u32 state;

		/* Stop command fetch, selecting immediate abort rather than
		 * waiting for an encoder interrupt that may never arrive. */
		disable_irq(jenc->irq);
		vcmd_set_register_mirror_value(dev->reg_mirror,
					       HWIF_VCMD_ABORT_MODE, 1);
		vcmd_write_register_value((const void *)dev->hwregs, dev->reg_mirror,
					  HWIF_VCMD_START_TRIGGER, 0);
		ret = read_poll_timeout(vcmd_get_register_value, state,
					state == HW_WORK_STATE_IDLE, 100, 10000, false,
					(const void *)dev->hwregs, dev->reg_mirror,
					HWIF_VCMD_WORK_STATE);
		if (ret)
			dev_warn(&venc_pdev->dev, "JPEG VCMD remained in state %u after abort\n", state);
		/* The private reset stops JPEG data DMA along with its VCMD.
		 * Keep the pools, attachments and clock alive until it succeeds. */
		ret = reset_control_assert(jenc->reset);
		if (ret) {
			__module_get(THIS_MODULE);
			dev_crit(&venc_pdev->dev, "unable to stop JPEG DMA: %d\n", ret);
			return ret;
		}
		udelay(2);
		ret = reset_control_deassert(jenc->reset);
		if (ret) {
			__module_get(THIS_MODULE);
			dev_crit(&venc_pdev->dev, "unable to reinitialize JPEG: %d\n", ret);
			return ret;
		}
		vc8000e_vcmd_reset(0);
		dev->duration_without_int = 0;
		dev->software_triger_abort = 0;
		enable_irq(jenc->irq);
	}
	ret = hantrovcmd_release(inode, file);
	atomic_set(&jenc->opened, 0);
	return ret;
}

static const struct file_operations jenc_fops = {
	.owner = THIS_MODULE,
	.open = ax630c_jenc_open,
	.release = ax630c_jenc_release,
	.unlocked_ioctl = ax630c_jenc_ioctl,
	.mmap = ax630c_jenc_mmap,
};

int enc_pm_runtime_get(u32 core_id)
{
	if (core_id || !venc_pdev)
		return -ENODEV;
	return pm_runtime_resume_and_get(&venc_pdev->dev);
}

int enc_pm_runtime_put(u32 core_id)
{
	if (core_id || !venc_pdev)
		return -ENODEV;
	return pm_runtime_put_autosuspend(&venc_pdev->dev);
}

int enc_reset_system(u32 core_id)
{
	/* The VCMD engine performs its own abort and reset on timeout. */
	return 0;
}

static int ax630c_jenc_runtime_suspend(struct device *dev)
{
	struct ax630c_jenc *jenc = dev_get_drvdata(dev);

	disable_irq(jenc->irq);
	clk_disable_unprepare(jenc->clk);
	return 0;
}

static int ax630c_jenc_runtime_resume(struct device *dev)
{
	struct ax630c_jenc *jenc = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(jenc->clk);
	if (ret)
		return ret;
	enable_irq(jenc->irq);
	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(ax630c_jenc_pm_ops,
				ax630c_jenc_runtime_suspend,
				ax630c_jenc_runtime_resume, NULL);

static int ax630c_jenc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ax630c_jenc *jenc;
	struct resource *regs;
	int ret;

	if (venc_pdev)
		return -EBUSY;

	regs = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!regs)
		return -EINVAL;

	jenc = devm_kzalloc(dev, sizeof(*jenc), GFP_KERNEL);
	if (!jenc)
		return -ENOMEM;
	mutex_init(&jenc->ioctl_lock);
	atomic_set(&jenc->opened, 0);
	jenc->irq = platform_get_irq(pdev, 0);
	if (jenc->irq < 0)
		return jenc->irq;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "32-bit DMA mask\n");

	jenc->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(jenc->clk))
		return dev_err_probe(dev, PTR_ERR(jenc->clk), "JENC clock\n");
	jenc->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(jenc->reset))
		return dev_err_probe(dev, PTR_ERR(jenc->reset), "JENC reset\n");
	/* The dedicated JENC mux has a 416 MHz OPP. Use it to leave room
	 * within a 60 Hz frame period for capture, conversion and publication. */
	jenc->initial_rate = clk_get_rate(jenc->clk);
	ret = clk_set_rate(jenc->clk, 416000000);
	if (ret)
		dev_warn(dev, "cannot select JENC clock: %d\n", ret);
	dev_info(dev, "JENC clock %lu Hz\n", clk_get_rate(jenc->clk));
	ret = clk_prepare_enable(jenc->clk);
	if (ret)
		goto restore_rate;
	ret = reset_control_deassert(jenc->reset);
	if (ret)
		goto disable_clk;

	platform_set_drvdata(pdev, jenc);
	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);

	venc_pdev = pdev;
	vcmd_fb_set_dev(dev);
	/* JPEG bitstreams and test input use default CMA. VIN is imported. */
	vcmd_fb_set_region(0, SZ_32M, true);
	venc_vcmd_core_num = 1;
	vc8000e_vcmd_core_array[0] = vc8000e_vcmd_core_array[1];
	vc8000e_vcmd_core_array[0].vcmd_base_addr = regs->start;
	vc8000e_vcmd_core_array[0].vcmd_irq = jenc->irq;
	vc8000e_vcmd_core_array[0].submodule_axife_addr[0] = 0xffff;

	ret = vc8000e_vcmd_init();
	if (ret)
		goto free_pools;
	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);
	return 0;

free_pools:
	vcmd_mem_cleanup();
	memset(&vcmd_buf_mem_pool, 0, sizeof(vcmd_buf_mem_pool));
	memset(&vcmd_status_buf_mem_pool, 0, sizeof(vcmd_status_buf_mem_pool));
	memset(&vcmd_registers_mem_pool, 0, sizeof(vcmd_registers_mem_pool));
	vcmd_fb_set_dev(NULL);
	venc_pdev = NULL;
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_set_suspended(dev);
	reset_control_assert(jenc->reset);
disable_clk:
	clk_disable_unprepare(jenc->clk);
restore_rate:
	clk_set_rate(jenc->clk, jenc->initial_rate);
	return ret;
}

static void ax630c_jenc_remove(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ax630c_jenc *jenc = platform_get_drvdata(pdev);
	int ret;

	ret = pm_runtime_resume_and_get(dev);
	pm_runtime_disable(dev);
	vc8000e_vcmd_cleanup(ret >= 0);
	vcmd_fb_set_dev(NULL);
	venc_pdev = NULL;
	if (ret >= 0) {
		reset_control_assert(jenc->reset);
		clk_disable_unprepare(jenc->clk);
		pm_runtime_put_noidle(dev);
	}
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_set_suspended(dev);
	clk_set_rate(jenc->clk, jenc->initial_rate);
}

static const struct of_device_id ax630c_jenc_of_match[] = {
	{ .compatible = "axera,ax630c-jenc-vcmd" },
	{ }
};
MODULE_DEVICE_TABLE(of, ax630c_jenc_of_match);

static struct platform_driver ax630c_jenc_driver = {
	.probe = ax630c_jenc_probe,
	.remove = ax630c_jenc_remove,
	.driver = {
		.name = "ax630c-jenc-vcmd",
		.pm = pm_ptr(&ax630c_jenc_pm_ops),
		.of_match_table = ax630c_jenc_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(ax630c_jenc_driver);

MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_DESCRIPTION("AX630C JPEG encoder VCMD");
