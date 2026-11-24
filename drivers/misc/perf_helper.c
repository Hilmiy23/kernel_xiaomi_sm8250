#include <linux/module.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/rtc.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/printk.h>
#include <linux/mm.h>
#include <linux/slab.h>

#define MAX_RECORD_NUM		2048
#define MAX_ONE_RECORD_SIZE	128

static DEFINE_SPINLOCK(plr_lock);
struct perflock_records_buff {
	char msg[MAX_ONE_RECORD_SIZE];
	struct timespec key_time;
};

struct perflock_records_buff plr_buff[MAX_RECORD_NUM];
static u32 plr_num;
static u32 index_head;
static u32 index_tail;

static void perflock_record(const char *perflock_msg)
{
	static int m;

	if (!perflock_msg)
		return;

	if (!spin_trylock(&plr_lock))
		return;

	index_tail = m;
	getnstimeofday(&plr_buff[m].key_time);
	snprintf(plr_buff[m++].msg, MAX_ONE_RECORD_SIZE, "%s", perflock_msg);

	if (m >= MAX_RECORD_NUM)
		m = 0;

	plr_num++;
	if (plr_num >= MAX_RECORD_NUM) {
		plr_num = MAX_RECORD_NUM;
		index_head = index_tail + 1;
		if (index_head >= MAX_RECORD_NUM)
			index_head = 0;
	}

	spin_unlock(&plr_lock);
}

static int perflock_records_show(struct seq_file *seq, void *v)
{
	struct perflock_records_buff *records;
	struct rtc_time tm;
	u32 count, head, i;

	records = kvmalloc_array(MAX_RECORD_NUM, sizeof(*records), GFP_KERNEL);
	if (!records)
		return -ENOMEM;

	spin_lock(&plr_lock);
	count = plr_num;
	head = count == MAX_RECORD_NUM ? index_head : 0;
	memcpy(records, plr_buff, count * sizeof(*records));
	spin_unlock(&plr_lock);

	for (i = 0; i < count; i++) {
		struct perflock_records_buff *record =
			&records[(head + i) % MAX_RECORD_NUM];

		rtc_time_to_tm(record->key_time.tv_sec, &tm);
		seq_printf(seq, "%d-%02d-%02d %02d:%02d:%02d UTC { %s }\n",
			tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
			tm.tm_hour, tm.tm_min, tm.tm_sec, record->msg);
	}
	kvfree(records);

	return 0;
}

static int perflock_records_open(struct inode *inode, struct file *file)
{
	return single_open(file, perflock_records_show, NULL);
}

static ssize_t perflock_records_write(struct file *file, const char __user *userbuf,
		size_t count, loff_t *data)
{
	char buf[MAX_ONE_RECORD_SIZE + 1] = {0};

	if (count > MAX_ONE_RECORD_SIZE)
		return -EINVAL;

	if (copy_from_user(buf, userbuf, count))
		return -EFAULT;

	perflock_record(buf);

	return count;
}

static const struct file_operations perflock_records_ops = {
	.open           = perflock_records_open,
	.read           = seq_read,
	.write		= perflock_records_write,
	.llseek         = seq_lseek,
	.release        = single_release,
};

static int __init perf_helper_init(void)
{
	struct proc_dir_entry *entry;

	entry = proc_create("perflock_records", 0664, NULL, &perflock_records_ops);
	if (!entry)
		printk(KERN_ERR "%s: create perflock_records node failed\n", __func__);

	return 0;
}

module_init(perf_helper_init);
