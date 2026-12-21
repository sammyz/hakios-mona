/*
 * Files of an ext4 volume, read only: what the modem's driver (hakios.mpss.c) needs from the phone's own partitions.
 * There is no code here that writes. Own work, from the layout in Linux's Documentation/filesystems/ext4.
 *
 * Refused, not guessed: a volume with features not known here or with a journal still to be replayed, blocks not of
 * 4096 bytes, files without extents, encrypted or inline ones, links. Every offset is checked against the volume.
 * The includer gives EXT4_ALLOC(size) (zeroed), EXT4_FREE(p, size) and the reader. Tested on the host with
 * tests/ext4_test.c against a partition's image.
 */
#ifndef _HAKIOS_EXT4_H_
#define _HAKIOS_EXT4_H_

#define EXT4_BLOCK              4096u
#define EXT4_ROOT               2u
/* filetype, extents, 64bit, flex_bg, csum_seed, largedir, encrypt (of single directories) */
#define EXT4_INCOMPAT_KNOWN     (0x2u | 0x40u | 0x80u | 0x200u | 0x2000u | 0x4000u | 0x10000u)

struct ext4_volume {
	int (*read)(void *context, uint64_t offset, uint8_t *dst, uint64_t length);     /* 0: done */
	void *context;
	uint64_t blocks;
	uint32_t groups, inodes, inodes_per_group, inode_size, desc_size;
	const char *why;                        /* why it was not opened */
};

struct ext4_file {
	uint8_t inode[160];
	uint64_t size;
	uint16_t mode;
};

static inline uint32_t
ext4_16(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8;
}

static inline uint32_t
ext4_32(const uint8_t *p)
{
	return ext4_16(p) | ext4_16(p + 2) << 16;
}

static bool
ext4_open(struct ext4_volume *v)
{
	uint8_t *s = EXT4_ALLOC(1024);
	uint32_t incompat;

	v->why = "not read";
	if (s == NULL || v->read(v->context, 1024, s, 1024) != 0) {
		goto out;
	}
	incompat = ext4_32(s + 96);
	v->inodes = ext4_32(s);
	v->inodes_per_group = ext4_32(s + 40);
	v->inode_size = ext4_16(s + 88);
	v->desc_size = (incompat & 0x80) ? ext4_16(s + 254) : 32;
	v->blocks = ext4_32(s + 4) | ((incompat & 0x80) ? (uint64_t)ext4_32(s + 336) << 32 : 0);
	v->groups = v->inodes_per_group ? (v->inodes + v->inodes_per_group - 1) / v->inodes_per_group : 0;
	if (ext4_16(s + 56) != 0xef53) {
		v->why = "no ext4 volume";
	} else if (ext4_32(s + 24) != 2) {
		v->why = "blocks not of 4096 bytes";
	} else if (incompat & 0x4) {
		v->why = "its journal is still to be replayed";
	} else if ((incompat & ~EXT4_INCOMPAT_KNOWN) || (incompat & 0x40) == 0) {
		v->why = "features not known here";
	} else if (v->inode_size < 128 || v->inode_size > EXT4_BLOCK || (v->inode_size & (v->inode_size - 1)) ||
	    v->desc_size < 32 || v->desc_size > 1024 || v->groups == 0 || v->blocks == 0 || ext4_32(s + 20) != 0) {
		v->why = "a superblock that is not as expected";
	} else {
		v->why = NULL;
	}
out:
	if (s != NULL) {
		EXT4_FREE(s, 1024);
	}
	return v->why == NULL;
}

static bool
ext4_inode(struct ext4_volume *v, uint32_t number, struct ext4_file *f)
{
	uint8_t d[64];
	uint32_t group, index;
	uint64_t table;

	if (number == 0 || number > v->inodes) {
		return false;
	}
	group = (number - 1) / v->inodes_per_group;
	index = (number - 1) % v->inodes_per_group;
	if (group >= v->groups || v->read(v->context, EXT4_BLOCK + (uint64_t)group * v->desc_size, d,
	    v->desc_size < 64 ? 32 : 64) != 0) {
		return false;
	}
	table = ext4_32(d + 8) | (v->desc_size >= 64 ? (uint64_t)ext4_32(d + 40) << 32 : 0);
	if (table == 0 || table + ((uint64_t)index * v->inode_size + 128) / EXT4_BLOCK >= v->blocks ||
	    v->read(v->context, table * EXT4_BLOCK + (uint64_t)index * v->inode_size, f->inode, 128) != 0) {
		return false;
	}
	f->mode = (uint16_t)ext4_16(f->inode);
	f->size = ext4_32(f->inode + 4) | (uint64_t)ext4_32(f->inode + 108) << 32;
	/* flags: extents wanted; not encrypted (0x800), not inline (0x10000000) */
	return (ext4_32(f->inode + 32) & 0x80000u) != 0 && (ext4_32(f->inode + 32) & 0x10000800u) == 0;
}

/* One node of the extent tree into dst (the whole file, zeroed: holes stay zero). */
static bool
ext4_extents(struct ext4_volume *v, const uint8_t *node, uint32_t room, uint32_t depth, uint8_t *dst, uint64_t size)
{
	uint32_t entries = ext4_16(node + 2);

	if (ext4_16(node) != 0xf30a || ext4_16(node + 6) != depth || depth > 5 || 12 + 12 * entries > room) {
		return false;
	}
	for (uint32_t e = 0; e < entries; e++) {
		const uint8_t *x = node + 12 + 12 * e;
		uint64_t first = ext4_32(x), at;

		if (depth != 0) {
			uint8_t *next;
			bool ok;

			at = ext4_32(x + 4) | (uint64_t)ext4_16(x + 8) << 32;
			if (at == 0 || at >= v->blocks || (next = EXT4_ALLOC(EXT4_BLOCK)) == NULL) {
				return false;
			}
			ok = v->read(v->context, at * EXT4_BLOCK, next, EXT4_BLOCK) == 0 &&
			    ext4_extents(v, next, EXT4_BLOCK, depth - 1, dst, size);
			EXT4_FREE(next, EXT4_BLOCK);
			if (!ok) {
				return false;
			}
		} else {
			uint32_t count = ext4_16(x + 4);
			bool unwritten = count > 32768;
			uint64_t from = first * EXT4_BLOCK, bytes;

			if (unwritten) {
				count -= 32768;
			}
			at = ext4_32(x + 8) | (uint64_t)ext4_16(x + 6) << 32;
			if (at == 0 || at + count > v->blocks) {
				return false;
			}
			if (unwritten || from >= size) {
				continue;
			}
			bytes = (uint64_t)count * EXT4_BLOCK < size - from ? (uint64_t)count * EXT4_BLOCK : size - from;
			if (v->read(v->context, at * EXT4_BLOCK, dst + from, bytes) != 0) {
				return false;
			}
		}
	}
	return true;
}

/* What an inode holds, whole, in memory of EXT4_ALLOC's (f->size bytes), or NULL. */
static uint8_t *
ext4_contents(struct ext4_volume *v, const struct ext4_file *f, uint64_t most)
{
	uint8_t *data;

	if (f->size == 0 || f->size > most || (data = EXT4_ALLOC(f->size)) == NULL) {
		return NULL;
	}
	if (!ext4_extents(v, f->inode + 40, 60, ext4_16(f->inode + 46), data, f->size)) {
		EXT4_FREE(data, f->size);
		return NULL;
	}
	return data;
}

/* A regular file by its path ("a/b/c", no links followed, no ".."), whole; EXT4_FREE(it, *size) is the caller's. */
static uint8_t *
ext4_file(struct ext4_volume *v, const char *path, uint64_t *size, uint64_t most)
{
	struct ext4_file f;
	uint32_t number = EXT4_ROOT;

	for (;;) {
		const char *end;
		uint32_t length, found = 0;
		uint8_t *names;

		while (*path == '/') {
			path++;
		}
		if (!ext4_inode(v, number, &f)) {
			return NULL;
		}
		if (*path == 0) {
			break;
		}
		for (end = path; *end != 0 && *end != '/'; end++) {
		}
		length = (uint32_t)(end - path);
		if ((f.mode & 0xf000) != 0x4000 || length > 255 || (path[0] == '.' && (length == 1 || (length == 2 && path[1] == '.'))) ||
		    (names = ext4_contents(v, &f, 4u << 20)) == NULL) {
			return NULL;
		}
		for (uint64_t at = 0; at + 8 <= f.size && found == 0;) {
			uint32_t record = ext4_16(names + at + 4), n = names[at + 6];

			if (record < 8 || (record & 3) || at + record > f.size || n + 8 > record) {
				break;
			}
			if (ext4_32(names + at) != 0 && n == length && memcmp(names + at + 8, path, length) == 0) {
				found = ext4_32(names + at);
			}
			at += record;
		}
		EXT4_FREE(names, f.size);
		if (found == 0) {
			return NULL;
		}
		number = found;
		path = end;
	}
	if ((f.mode & 0xf000) != 0x8000) {
		return NULL;
	}
	*size = f.size;
	return ext4_contents(v, &f, most);
}

#endif
