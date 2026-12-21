# $FreeBSD$
#
# Common rules for building firmware.  Note this gets auto-included
# by the subdir Makefile's as a consequence of included bsd.kmod.mk.

.PATH: ${SRCTOP}/sys/contrib/dev/athn

FIRMWS=	${IMG}.fw:${KMOD}:111

# FIRMWARE_LICENSE= clearbsd	
