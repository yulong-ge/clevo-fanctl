CC = gcc
CFLAGS = -O2 -Wall -Wextra
TARGET = clevo-fanctl
SRC = clevo-fanctl.c
INSTALL_PATH = /usr/local/bin

.PHONY: all clean install uninstall

all: $(TARGET)

$(TARGET): $(SRC)
	$(CC) $(CFLAGS) -o $@ $<

clean:
	rm -f $(TARGET)

install: all
	install -m 755 $(TARGET) $(INSTALL_PATH)/

uninstall:
	rm -f $(INSTALL_PATH)/$(TARGET)