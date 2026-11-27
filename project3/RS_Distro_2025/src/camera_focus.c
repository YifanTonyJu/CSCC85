/* Standalone V4L2 camera focus tool. Generated with AI for CSCC85 Project 3. */
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

static int camera_ioctl(int fd, unsigned long request, void *arg)
{
    int result;
    do {
        result = ioctl(fd, request, arg);
    } while (result < 0 && errno == EINTR);
    return result;
}

/* Return 1 for a supported control, 0 for an absent control, -1 on error. */
static int query(int fd, unsigned id, struct v4l2_queryctrl *info)
{
    *info = (struct v4l2_queryctrl){ .id = id };
    if (camera_ioctl(fd, VIDIOC_QUERYCTRL, info) < 0) {
        if (errno == EINVAL) return 0;
        perror("Query camera focus controls");
        return -1;
    }
    return !(info->flags & V4L2_CTRL_FLAG_DISABLED);
}

static int control(int fd, unsigned long request, unsigned id, int *value)
{
    struct v4l2_ext_control item = { .id = id, .value = *value };
    struct v4l2_ext_controls group = {
        .ctrl_class = V4L2_CTRL_CLASS_CAMERA, .count = 1, .controls = &item
    };
    if (camera_ioctl(fd, request, &group) < 0) {
        int saved_errno = errno;
        fprintf(stderr, "%s %s: %s\n", request == VIDIOC_G_EXT_CTRLS ? "Read" : "Set",
                id == V4L2_CID_FOCUS_AUTO ? "autofocus" : "manual focus",
                strerror(saved_errno));
        return -1;
    }
    *value = item.value;
    return 0;
}

static int run(int fd, const char *arg)
{
    struct v4l2_queryctrl autofocus, focus;
    int has_auto = query(fd, V4L2_CID_FOCUS_AUTO, &autofocus);
    int has_focus = query(fd, V4L2_CID_FOCUS_ABSOLUTE, &focus);
    if (has_auto < 0 || has_focus < 0) return 1;

    int auto_mode = 0;
    if (has_auto && control(fd, VIDIOC_G_EXT_CTRLS, autofocus.id, &auto_mode) < 0) return 1;
    if (!arg) {
        if (has_auto) printf("Continuous autofocus: %s\n", auto_mode ? "on" : "off");
        else puts("Continuous autofocus control unavailable.");
    }
    if (arg && strcmp(arg, "auto") == 0) {
        if (!has_auto) {
            fputs("This device does not expose continuous autofocus.\n", stderr);
            return 1;
        }
        int on = 1;
        if (control(fd, VIDIOC_S_EXT_CTRLS, autofocus.id, &on) < 0) return 1;
        if (control(fd, VIDIOC_G_EXT_CTRLS, autofocus.id, &on) < 0) return 1;
        printf("Continuous autofocus: %s\n", on ? "on" : "off");
        return !on;
    }
    if (!has_focus) {
        fputs("This device does not expose standard absolute focus control.\n", stderr);
        return 1;
    }
    int step = focus.step > 0 ? focus.step : 1;
    printf("Manual focus: min=%d max=%d step=%d default=%d\n",
           focus.minimum, focus.maximum, step, focus.default_value);
    if (!arg) {
        if (!(focus.flags & V4L2_CTRL_FLAG_INACTIVE)) {
            int current = 0;
            if (control(fd, VIDIOC_G_EXT_CTRLS, focus.id, &current) < 0) return 1;
            printf("Current manual setting: %d\n", current);
        }
        return 0;
    }

    char *end;
    errno = 0;
    long number = strtol(arg, &end, 10);
    if (errno || end == arg || *end || number < focus.minimum || number > focus.maximum ||
        ((int64_t)number - focus.minimum) % step != 0) {
        fputs("Choose a value within the displayed range, using the displayed step.\n", stderr);
        return 1;
    }
    if (focus.flags & (V4L2_CTRL_FLAG_GRABBED | V4L2_CTRL_FLAG_READ_ONLY)) {
        fputs("The manual focus control is currently locked or read-only.\n", stderr);
        return 1;
    }

    int changed_auto = has_auto && auto_mode;
    int value = (int)number;
    int off = 0;
    if (changed_auto && control(fd, VIDIOC_S_EXT_CTRLS, autofocus.id, &off) < 0) return 1;
    if (control(fd, VIDIOC_S_EXT_CTRLS, focus.id, &value) == 0 &&
        control(fd, VIDIOC_G_EXT_CTRLS, focus.id, &value) == 0 &&
        (!has_auto || control(fd, VIDIOC_G_EXT_CTRLS, autofocus.id, &off) == 0)) {
        if (!off && value == number) {
            printf("Fixed focus confirmed: %d\n", value);
            return 0;
        }
        fprintf(stderr, "Requested %ld, read back %d (autofocus %s).\n",
                number, value, off ? "on" : "off");
    }
    if (changed_auto) {
        fputs("Could not confirm fixed focus. Restoring autofocus.\n", stderr);
        control(fd, VIDIOC_S_EXT_CTRLS, autofocus.id, &auto_mode);
    }
    return 1;
}

int main(int argc, char **argv)
{
    if (argc < 2 || argc > 3) {
        fprintf(stderr, "Usage: %s /dev/videoN [VALUE | auto]\n", argv[0]);
        return 1;
    }
    int fd = open(argv[1], (argc == 2 ? O_RDONLY : O_RDWR) | O_NONBLOCK);
    if (fd < 0) {
        perror(argv[1]);
        return 1;
    }
    int result = run(fd, argc == 3 ? argv[2] : NULL);
    close(fd);
    return result;
}
