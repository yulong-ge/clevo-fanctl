CC = gcc
CFLAGS = -O2 -Wall -Wextra -Werror
LDLIBS = -ldl -lm
TARGET = clevo-fanctl
SRC = clevo-fanctl.c
INSTALL_PATH = /usr/local/bin

.PHONY: all clean install uninstall test

all: $(TARGET)

$(TARGET): $(SRC) fan-policy.h fan-config.h fan-ec-policy.h
	$(CC) $(CFLAGS) -o $@ $(SRC) $(LDLIBS)

test: fan-policy-test.c fan-policy.h fan-config.h fan-ec-policy.h
	@set -eu; test_binary=$$(mktemp); trap 'rm -f "$$test_binary"' EXIT; \
	$(CC) $(CFLAGS) -o "$$test_binary" fan-policy-test.c -lm; "$$test_binary"

clean:
	rm -f $(TARGET)

install: all
	install -m 755 $(TARGET) $(INSTALL_PATH)/

uninstall:
	rm -f $(INSTALL_PATH)/$(TARGET)
