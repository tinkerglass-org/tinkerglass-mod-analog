// SPDX-License-Identifier: AGPL-3.0-or-later
/* Exercise the actual interface claim and standard configuration read without USB. */
#include <assert.h>
#include <stdarg.h>
#include <unistd.h>
/* Fortified glibc can turn pread into __pread_chk before link wrapping. */
static ssize_t descriptors(int, void *, size_t, off_t);
#define pread descriptors
#include "../view/radio.c"
#undef pread

enum { READY, INVALID_DESC, BUSY, UNPLUGGED, TIMEOUT, EMPTY, INACTIVE };
static int scenario;
static ssize_t descriptors(int fd, void *out, size_t count, off_t offset) {
    const unsigned char d[] = {9,4,10,0,2,0,0,0,0,7,5,1,2,0,0,0,7,5,129,2,0,0,0};
    assert(fd == 123 && count >= sizeof d && offset == 0);
    memcpy(out, d, sizeof d);
    return scenario == INVALID_DESC ? 5 : (ssize_t)sizeof d;
}
int __wrap_ioctl(int fd, unsigned long op, ...) {
    va_list ap;
    va_start(ap, op);
    assert(fd == 123);
    if (op == USBDEVFS_CLAIMINTERFACE) {
        assert(*va_arg(ap, unsigned *) == IFACE);
        va_end(ap);
        if (scenario == BUSY) { errno = EBUSY; return -1; }
        return 0;
    }
    assert(op == USBDEVFS_CONTROL);
    struct usbdevfs_ctrltransfer *q = va_arg(ap, struct usbdevfs_ctrltransfer *);
    va_end(ap);
    assert(q->bRequestType == USB_DIR_IN && q->bRequest == USB_REQ_GET_CONFIGURATION);
    assert(q->wLength == 1 && !q->wValue && !q->wIndex && q->timeout == 500);
    if (scenario == UNPLUGGED || scenario == TIMEOUT) {
        errno = scenario == UNPLUGGED ? ENODEV : ETIMEDOUT;
        return -1;
    }
    if (scenario == EMPTY) return 0;
    *(uint8_t *)q->data = scenario == INACTIVE ? 0 : 1;
    return 1;
}

int main(void) {
    assert(!radio_interface_ready(-1));
    for (scenario = READY; scenario <= INACTIVE; scenario++) {
        assert(radio_interface_ready(123) == (scenario == READY));
        assert(R.fd == -1);
    }
    return 0;
}
