/* SPDX-License-Identifier: GPL-2.0-only */
#include <fcntl.h>
#include <linux/videodev2.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

/* No stream is started. Query idle subdevices and request DMA-BUF slots. */
int main(void)
{
	int found = 0, errors = 0, queues = 0;
	char name[80], dev[128];

	for (int i = 0; i < 64; ++i) {
		snprintf(dev, sizeof(dev), "/sys/class/video4linux/v4l-subdev%d/name", i);
		FILE *f = fopen(dev, "re");
		if (!f)
			continue;
		int ok = fscanf(f, "%79s", name);
		fclose(f);
		if (ok != 1 || (strcmp(name, "imx219") && strcmp(name, "ov02a10")))
			continue;
		snprintf(dev, sizeof(dev), "/dev/v4l-subdev%d", i);
		int fd = open(dev, O_RDONLY | O_CLOEXEC);
		struct v4l2_control side = { .id = V4L2_CID_CAMERA_ORIENTATION };
		struct v4l2_control angle = { .id = V4L2_CID_CAMERA_SENSOR_ROTATION };
		if (fd < 0 || ioctl(fd, VIDIOC_G_CTRL, &side) ||
		    ioctl(fd, VIDIOC_G_CTRL, &angle)) {
			perror(dev);
			errors++;
		} else {
			int rear = !strcmp(name, "imx219");
			printf("%s %s orientation=%d rotation=%d Android=%d\n",
			       dev, name, side.value, angle.value, (360 - angle.value) % 360);
			if (side.value != (rear ? V4L2_CAMERA_ORIENTATION_BACK :
						   V4L2_CAMERA_ORIENTATION_FRONT) ||
			    angle.value != (rear ? 270 : 90))
				errors++;
			found++;
		}
		if (fd >= 0)
			close(fd);
	}

	for (int i = 0; i < 6; ++i) {
		snprintf(dev, sizeof(dev), "/dev/video%d", i);
		int fd = open(dev, O_RDWR | O_NONBLOCK | O_CLOEXEC);
		struct v4l2_capability cap = {0};
		struct v4l2_requestbuffers q = {
			.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
			.memory = V4L2_MEMORY_DMABUF,
			.count = 4,
		};
		if (fd < 0 || ioctl(fd, VIDIOC_QUERYCAP, &cap) ||
		    !strstr((const char *)cap.driver, "camss") ||
		    ioctl(fd, VIDIOC_REQBUFS, &q)) {
			fprintf(stderr, "%s driver=%s ", dev, cap.driver);
			perror("query");
			errors++;
		} else {
			printf("%s requested=4 allocated=%u\n", dev, q.count);
			errors += q.count != 8;
			queues++;
			q.count = 0;
			if (ioctl(fd, VIDIOC_REQBUFS, &q))
				errors++;
		}
		if (fd >= 0)
			close(fd);
	}
	return errors || found != 2 || queues != 6;
}
