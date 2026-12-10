CC = qcc
CFLAGS = -O2 -Wall -Wextra -I. -lsocket -lm

all: drivesafe_x86_64 drivesafe_aarch64le

drivesafe_x86_64: drivesafe_sdv.c
	$(CC) -Vgcc_ntox86_64 $(CFLAGS) -o $@ $<

drivesafe_aarch64le: drivesafe_sdv.c
	$(CC) -Vgcc_ntoaarch64le $(CFLAGS) -o $@ $<

clean:
	rm -f drivesafe_x86_64 drivesafe_aarch64le
