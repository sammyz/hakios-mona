/*
 * if_test IF [HOST-ADDRESS PORT NAME [KB]] -- does this one interface carry traffic, whatever the default route is?
 * Every socket is bound to IF (IP_BOUND_IF). A DNS question to a public resolver over UDP, then an HTTP request over
 * TCP (default: example.com's page through the address the DNS answer gave) and how fast its answer came.
 * No address is printed.
 */
#include <arpa/inet.h>
#include <errno.h>
#include <net/if.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>
#include <fcntl.h>

static double
now(void)
{
	struct timeval t;

	gettimeofday(&t, NULL);
	return t.tv_sec + t.tv_usec / 1e6;
}

static int
bound_socket(int type, unsigned index)
{
	int s = socket(AF_INET, type, 0);

	if (s >= 0 && setsockopt(s, IPPROTO_IP, IP_BOUND_IF, &index, sizeof(index)) != 0) {
		printf("if_test: IP_BOUND_IF: %s\n", strerror(errno));
		close(s);
		return -1;
	}
	return s;
}

/* The first A record of `name` from the resolver at `server`. */
static in_addr_t
ask_dns(unsigned index, const char *server, const char *name)
{
	uint8_t q[512] = { 0x48, 0x4b, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0 }, *p = q + 12;
	struct sockaddr_in to = { .sin_len = sizeof(to), .sin_family = AF_INET, .sin_port = htons(53) };
	int s = bound_socket(SOCK_DGRAM, index);
	in_addr_t found = 0;

	inet_pton(AF_INET, server, &to.sin_addr);
	for (const char *n = name; *n != 0;) {
		size_t l = strcspn(n, ".");

		if (l > 63 || p + l + 6 > q + sizeof(q)) {
			close(s);
			return 0;
		}
		*p++ = (uint8_t)l;
		memcpy(p, n, l);
		p += l;
		n += l + (n[l] == '.');
	}
	*p++ = 0; *p++ = 0; *p++ = 1; *p++ = 0; *p++ = 1;
	for (int try = 0; s >= 0 && try < 3 && found == 0; try++) {
		struct pollfd w = { .fd = s, .events = POLLIN };
		double t0 = now();
		uint8_t a[1500];
		ssize_t n;

		if (sendto(s, q, (size_t)(p - q), 0, (struct sockaddr *)&to, sizeof(to)) < 0) {
			printf("if_test: DNS question not sent: %s\n", strerror(errno));
			break;
		}
		if (poll(&w, 1, 3000) <= 0) {
			printf("if_test: DNS: no answer in 3 s (try %d)\n", try + 1);
			continue;
		}
		n = recv(s, a, sizeof(a), 0);
		printf("if_test: DNS: AN ANSWER of %zd bytes after %.0f ms\n", n, (now() - t0) * 1e3);
		for (ssize_t i = p - q; i + 16 <= n; i++) {     /* an A record: name pointer, type 1, class 1, length 4 */
			if (a[i] == 0xc0 && a[i + 2] == 0 && a[i + 3] == 1 && a[i + 4] == 0 && a[i + 5] == 1 && a[i + 10] == 0 && a[i + 11] == 4) {
				memcpy(&found, a + i + 12, 4);
				break;
			}
		}
	}
	close(s);
	return found;
}

int
main(int argc, char **argv)
{
	const char *interface = argc > 1 ? argv[1] : "en1", *name = argc > 4 ? argv[4] : "example.com", *path = argc > 5 ? argv[5] : "/";
	unsigned index = if_nametoindex(interface);
	struct sockaddr_in to = { .sin_len = sizeof(to), .sin_family = AF_INET, .sin_port = htons(80) };
	struct timeval limit = { .tv_sec = 15 };
	char buffer[16384];
	size_t total = 0;
	double t0;
	int s;

	setvbuf(stdout, NULL, _IOLBF, 0);
	if (index == 0) {
		printf("if_test: no %s\n", interface);
		return 1;
	}
	if (argc > 3) {
		inet_pton(AF_INET, argv[2], &to.sin_addr);
		to.sin_port = htons((uint16_t)atoi(argv[3]));
	} else {
		to.sin_addr.s_addr = ask_dns(index, "1.1.1.1", name);
	}
	if (to.sin_addr.s_addr == 0 || (s = bound_socket(SOCK_STREAM, index)) < 0) {
		printf("if_test: %s: no address for %s: NOT WORKING\n", interface, name);
		return 1;
	}
	setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &limit, sizeof(limit));
	t0 = now();
	{
		struct pollfd w = { .fd = s, .events = POLLOUT };
		int error = 0;
		socklen_t l = sizeof(error);

		fcntl(s, F_SETFL, O_NONBLOCK);
		if (connect(s, (struct sockaddr *)&to, sizeof(to)) != 0 && errno != EINPROGRESS) {
			error = errno;
		} else if (poll(&w, 1, 10000) <= 0) {
			error = ETIMEDOUT;
		} else {
			getsockopt(s, SOL_SOCKET, SO_ERROR, &error, &l);
		}
		fcntl(s, F_SETFL, 0);
		if (error != 0) {
			printf("if_test: TCP: not connected: %s\n", strerror(error));
			return 1;
		}
	}
	printf("if_test: TCP: CONNECTED after %.0f ms\n", (now() - t0) * 1e3);
	snprintf(buffer, sizeof(buffer), "GET %s HTTP/1.1\r\nHost: %s\r\nUser-Agent: if_test\r\nConnection: close\r\n\r\n", path, name);
	send(s, buffer, strlen(buffer), 0);
	t0 = now();
	for (ssize_t n; (n = recv(s, buffer, sizeof(buffer) - 1, 0)) > 0 && now() - t0 < 25;) {
		if (total == 0) {
			buffer[n] = 0;
			printf("if_test: HTTP: %.*s\n", (int)strcspn(buffer, "\r\n"), buffer);
		}
		total += (size_t)n;
	}
	printf("if_test: %s: %zu bytes in %.2f s (%.2f Mbit/s)\n", interface, total, now() - t0, total * 8 / 1e6 / (now() - t0));
	return total == 0;
}
