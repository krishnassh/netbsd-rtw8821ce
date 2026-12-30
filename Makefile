# Build on NetBSD with the kernel source in /usr/src/sys
S?=	/usr/src/sys

KMOD=	if_rtwce
IOCONF=	rtwce.ioconf
SRCS=	if_rtwce.c rtwce_hw.c rtwce_phy.c
WARNS?=	5

# generate ioconf.c from rtwce.ioconf
_BSD_IOCONF_MK_USER_=1
.include <bsd.ioconf.mk>

.include <bsd.kmodule.mk>
