// cad_c_test.c — acceptance test for T-190: the C API in include/cad/cad.h (docs/algorithms/c_api.md),
// compiled as C11 so the header is proven to be C.
//
// - cad_version: non-empty;
// - cad_part_build on SPEC §0's bracket: CAD_OK, the part name, 23 face names in order, NULL past the
//   end, the mesh volume 109668.881;
// - export: a size query (buffer NULL), CAD_BUFFER_TOO_SMALL with the size and nothing written, then
//   the bytes: STEP text with the header and 23 named faces, binary STL with header "cad export" and
//   84 + 50 * triangles bytes, a 3MF zip, OBJ text starting "o bracket"; the same bytes twice;
// - failures: a parse error (the line in message, truncated and NUL-terminated, *out NULL), not a
//   part, a build error; NULL arguments (CAD_BAD_ARGUMENT, 0, NULL); cad_part_free(NULL);
// Prints one line per failed check and returns 1 when any failed.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cad/cad.h"

static int failures = 0;

#define CHECK(cond)                                                     \
  do {                                                                  \
    if (!(cond)) {                                                      \
      printf("%s:%d: CHECK FAILED: %s\n", __FILE__, __LINE__, #cond); \
      ++failures;                                                       \
    }                                                                   \
  } while (0)

static const char* kBracket =
    "part \"bracket\" {\n  units mm\n  material \"6061-T6\"\n  process mill_3axis { stock block(100, 60, 20) }\n"
    "  setup top { access +Z }\n  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
    "  op pocket \"cable_slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
    "    depth 8\n    corner_radius 3\n  }\n"
    "  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
    "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n}\n";

static const char* kNames[23] = {
    "stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]", "stock.side[-X]",
    "top_face.floor", "cable_slot.floor", "cable_slot.wall[-Y]", "cable_slot.corner[+X-Y]",
    "cable_slot.wall[+X]", "cable_slot.corner[+X+Y]", "cable_slot.wall[+Y]", "cable_slot.corner[-X+Y]",
    "cable_slot.wall[-X]", "cable_slot.corner[-X-Y]", "mount[1].bore", "mount[1].floor", "mount[2].bore",
    "mount[2].floor", "mount[3].bore", "mount[3].floor", "mount[4].bore", "mount[4].floor"};

static int contains(const unsigned char* b, size_t n, const char* s) {
  const size_t m = strlen(s);
  for (size_t i = 0; i + m <= n; ++i) {
    if (memcmp(b + i, s, m) == 0) return 1;
  }
  return 0;
}

static size_t count(const unsigned char* b, size_t n, const char* s) {
  const size_t m = strlen(s);
  size_t c = 0;
  for (size_t i = 0; i + m <= n; ++i) {
    if (memcmp(b + i, s, m) == 0) ++c;
  }
  return c;
}

/* Exports part in format into a fresh buffer; *n is its size. NULL on failure. */
static unsigned char* export_all(const cad_part* part, cad_format format, size_t* n) {
  size_t size = 0;
  if (cad_part_export(part, format, NULL, 0, &size) != CAD_OK || size == 0) return NULL;
  unsigned char* buf = (unsigned char*)malloc(size);
  if (!buf) return NULL;
  size_t written = 0;
  if (cad_part_export(part, format, buf, size, &written) != CAD_OK || written != size) {
    free(buf);
    return NULL;
  }
  *n = size;
  return buf;
}

int main(void) {
  CHECK(cad_version() != NULL && cad_version()[0] != '\0');

  /* --- build -------------------------------------------------------------------------------- */
  cad_part* part = NULL;
  char message[200] = "untouched";
  CHECK(cad_part_build(kBracket, strlen(kBracket), "bracket.part", &part, message, sizeof message) == CAD_OK);
  CHECK(part != NULL);
  if (!part) {
    printf("%d failures\n", failures);
    return 1;
  }
  CHECK(strcmp(message, "untouched") == 0);
  CHECK(strcmp(cad_part_name(part), "bracket") == 0);
  CHECK(cad_part_face_count(part) == 23);
  for (size_t i = 0; i < 23; ++i) {
    const char* n = cad_part_face_name(part, i);
    CHECK(n != NULL && strcmp(n, kNames[i]) == 0);
  }
  CHECK(cad_part_face_name(part, 23) == NULL);
  double volume = 0.0;
  CHECK(cad_part_volume(part, &volume) == CAD_OK);
  CHECK(volume > 109668.8805 && volume < 109668.8815);

  /* --- export ------------------------------------------------------------------------------- */
  size_t size = 0;
  CHECK(cad_part_export(part, CAD_FORMAT_STEP, NULL, 0, &size) == CAD_OK && size > 1000);
  unsigned char small[16];
  memset(small, 0xAB, sizeof small);
  size_t got = 0;
  CHECK(cad_part_export(part, CAD_FORMAT_STEP, small, sizeof small, &got) == CAD_BUFFER_TOO_SMALL);
  CHECK(got == size && small[0] == 0xAB && small[15] == 0xAB);

  size_t n = 0;
  unsigned char* step = export_all(part, CAD_FORMAT_STEP, &n);
  CHECK(step != NULL);
  if (step) {
    CHECK(n >= 14 && memcmp(step, "ISO-10303-21;\n", 14) == 0);
    CHECK(contains(step, n, "FILE_NAME('bracket','1970-01-01T00:00:00',(''),(''),'cad "));
    CHECK(count(step, n, "=ADVANCED_FACE(") == 23);
    CHECK(contains(step, n, "=ADVANCED_FACE('cable_slot.corner[+X+Y]',("));
    CHECK(contains(step, n, "END-ISO-10303-21;\n"));
    size_t n2 = 0;
    unsigned char* again = export_all(part, CAD_FORMAT_STEP, &n2);
    CHECK(again != NULL && n2 == n && memcmp(again, step, n) == 0);
    free(again);
    free(step);
  }
  unsigned char* stl = export_all(part, CAD_FORMAT_STL, &n);
  CHECK(stl != NULL);
  if (stl) {
    CHECK(n > 84 && memcmp(stl, "cad export", 10) == 0);
    const size_t tris = (size_t)stl[80] | ((size_t)stl[81] << 8) | ((size_t)stl[82] << 16) | ((size_t)stl[83] << 24);
    CHECK(tris > 100 && n == 84 + 50 * tris);
    free(stl);
  }
  unsigned char* tmf = export_all(part, CAD_FORMAT_3MF, &n);
  CHECK(tmf != NULL && n > 4 && tmf[0] == 'P' && tmf[1] == 'K' && tmf[2] == 3 && tmf[3] == 4);
  free(tmf);
  unsigned char* obj = export_all(part, CAD_FORMAT_OBJ, &n);
  CHECK(obj != NULL && n > 12 && memcmp(obj, "o bracket\nv ", 12) == 0);
  free(obj);
  CHECK(cad_part_export(part, (cad_format)99, NULL, 0, &size) == CAD_BAD_ARGUMENT);
  CHECK(cad_part_export(part, CAD_FORMAT_STL, NULL, 0, NULL) == CAD_BAD_ARGUMENT);
  cad_part_free(part);

  /* --- failures ----------------------------------------------------------------------------- */
  const char* bad = "part \"p\" {\n  units mm\n  process {\n}\n";
  part = (cad_part*)&failures; /* any non-NULL value: must become NULL */
  CHECK(cad_part_build(bad, strlen(bad), "x.part", &part, message, sizeof message) == CAD_PARSE_ERROR);
  CHECK(part == NULL && strcmp(message, "x.part:5:1: error: expected '}'") == 0);
  char tiny[8];
  CHECK(cad_part_build(bad, strlen(bad), "x.part", &part, tiny, sizeof tiny) == CAD_PARSE_ERROR);
  CHECK(strcmp(tiny, "x.part:") == 0);
  CHECK(cad_part_build(bad, strlen(bad), "x.part", &part, NULL, 0) == CAD_PARSE_ERROR);
  const char* asm_text = "assembly \"a\" {\n}\n";
  CHECK(cad_part_build(asm_text, strlen(asm_text), "a.asm", &part, message, sizeof message) == CAD_NOT_A_PART);
  CHECK(part == NULL && strcmp(message, "a.asm:1:1: error: not a part: the C API builds `part` files") == 0);
  const char* deep =
      "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
      "  setup top { access +Z }\n  op face_mill \"f\" {\n    setup top\n    depth 30\n  }\n}\n";
  CHECK(cad_part_build(deep, strlen(deep), "p.part", &part, message, sizeof message) == CAD_BUILD_ERROR);
  CHECK(part == NULL && strcmp(message, "p.part:5:3: error: op \"f\": op: too_deep") == 0);
  /* The length counts: the source is not read past it. */
  CHECK(cad_part_build(kBracket, 10, "cut.part", &part, message, sizeof message) == CAD_PARSE_ERROR);

  CHECK(cad_part_build(NULL, 3, "x", &part, message, sizeof message) == CAD_BAD_ARGUMENT);
  CHECK(cad_part_build(kBracket, strlen(kBracket), "x", NULL, message, sizeof message) == CAD_BAD_ARGUMENT);
  CHECK(cad_part_build(kBracket, strlen(kBracket), NULL, &part, message, sizeof message) == CAD_BAD_ARGUMENT);
  CHECK(cad_part_name(NULL) == NULL && cad_part_face_count(NULL) == 0 && cad_part_face_name(NULL, 0) == NULL);
  CHECK(cad_part_volume(NULL, &volume) == CAD_BAD_ARGUMENT);
  CHECK(cad_part_export(NULL, CAD_FORMAT_STL, NULL, 0, &size) == CAD_BAD_ARGUMENT);
  cad_part_free(NULL);

  if (failures) printf("%d failures\n", failures);
  return failures ? 1 : 0;
}
