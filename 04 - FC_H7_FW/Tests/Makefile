# Host tests of the parts without hardware:  make
CFLAGS = -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined
run: watch_test
	./watch_test
watch_test: test_watch.c ../app/watch.c ../app/watch.h
	$(CC) $(CFLAGS) -I../app test_watch.c ../app/watch.c -o $@
clean:
	rm -f watch_test
.PHONY: run clean
