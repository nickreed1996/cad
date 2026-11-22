// cad.h — the public C11 API of the kernel (SPEC §10 "C API", D-002, docs/algorithms/c_api.md). A
// front end or a script in any language calls these functions through the C ABI: it builds a part from
// source text, reads its name, its face names and its volume, and exports it as STEP, STL, 3MF or OBJ
// into memory the caller owns. Phase 1 covers what the CLI does for one part; the checks, the diff and
// the history come in later phases.
//
// Ownership. A part is created by cad_part_build and released by cad_part_free; the caller never frees
// anything else. The strings a part hands out (cad_part_name, cad_part_face_name) belong to the part and
// stay valid until it is freed. cad_version's string is static.
//
// Errors. Every fallible call returns a cad_status. A failed build writes the line `cad build` prints,
// without its trailing newline, into the caller's `message` buffer and returns the status saying which
// step failed. A status of CAD_BAD_ARGUMENT means the call was wrong and wrote nothing.
//
// Buffers. cad_part_export writes into caller memory. buffer == NULL asks for the size only; a buffer
// smaller than the file gives CAD_BUFFER_TOO_SMALL with *size set and nothing written; otherwise the
// bytes are copied and *size is their count. No allocation crosses the boundary.
//
// No exception crosses the boundary: the kernel returns expected failures as values, and running out of
// memory terminates (D-002).
//
// Determinism. The same source text gives the same part, names, volume and exported bytes in every
// build (D-004): the API calls the same functions the CLI calls.
#pragma once

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// An opaque built part. Only cad_part_build creates one and only cad_part_free releases it.
typedef struct cad_part cad_part;

// The result of one call. CAD_OK means it succeeded. CAD_PARSE_ERROR, CAD_NOT_A_PART and
// CAD_BUILD_ERROR come from cad_part_build; CAD_MESH_ERROR and CAD_EXPORT_ERROR from
// cad_part_volume and cad_part_export; CAD_BAD_ARGUMENT means a null or out-of-range argument, with
// nothing written; CAD_BUFFER_TOO_SMALL means the export buffer was too small and nothing was written.
typedef enum cad_status {
  CAD_OK = 0,
  CAD_PARSE_ERROR = 1,
  CAD_NOT_A_PART = 2,
  CAD_BUILD_ERROR = 3,
  CAD_MESH_ERROR = 4,
  CAD_EXPORT_ERROR = 5,
  CAD_BAD_ARGUMENT = 6,
  CAD_BUFFER_TOO_SMALL = 7
} cad_status;

// The file format cad_part_export writes.
typedef enum cad_format {
  CAD_FORMAT_STEP = 0,
  CAD_FORMAT_STL = 1,
  CAD_FORMAT_3MF = 2,
  CAD_FORMAT_OBJ = 3
} cad_format;

// The library version, as the characters "MAJOR.MINOR.PATCH". The string is static and never freed.
const char* cad_version(void);

// Builds the part written in source.
// In: source, length bytes of part source text; source may be NULL only when length is 0. file_name
// names the source in a message and is never opened. message and capacity are the buffer for the line
// describing a failure; message may be NULL and capacity may be 0, and then nothing is written.
// Out: on success *out is the new part, freed by cad_part_free, and the return is CAD_OK. On failure
// *out is NULL and the return says why: CAD_PARSE_ERROR for a file that does not lex and parse,
// CAD_NOT_A_PART when the top-level statement is not `part`, CAD_BUILD_ERROR when building it fails.
// CAD_BAD_ARGUMENT (nothing written at all) when out or file_name is NULL, or source is NULL with
// length > 0. The length bytes are the whole input: a NUL inside them is a byte, and nothing past
// them is read.
cad_status cad_part_build(const char* source, size_t length, const char* file_name, cad_part** out,
                          char* message, size_t capacity);

// Releases a part, or does nothing when part is NULL. Strings from the part stop being valid here.
void cad_part_free(cad_part* part);

// The part's name, from its own statement. NULL when part is NULL. Owned by the part.
const char* cad_part_name(const cad_part* part);

// How many faces the part has, so how many names cad_part_face_name answers for. 0 when part is NULL.
size_t cad_part_face_count(const cad_part* part);

// The name of face index, in the body's face order. NULL when part is NULL or index is past the last
// face. Owned by the part.
const char* cad_part_face_name(const cad_part* part, size_t index);

// The part's volume (mm^3), measured on the part's mesh.
// Out: CAD_OK and *volume set; CAD_BAD_ARGUMENT when part or volume is NULL; CAD_MESH_ERROR when the
// part cannot be meshed, leaving *volume untouched.
cad_status cad_part_volume(const cad_part* part, double* volume);

// Exports the part in the given format.
// In: buffer and capacity are the caller's memory; buffer may be NULL to ask for the size only, and
// capacity is then ignored.
// Out: CAD_OK and *size the byte count — the bytes copied into buffer when one was given, nothing
// copied when buffer is NULL. CAD_BUFFER_TOO_SMALL with *size the needed count and nothing written.
// CAD_MESH_ERROR when the part cannot be meshed (STL, 3MF and OBJ need a mesh), CAD_EXPORT_ERROR when
// the format refuses the body. CAD_BAD_ARGUMENT for a NULL part, a NULL size, or a format that is not
// one of the four.
cad_status cad_part_export(const cad_part* part, cad_format format, unsigned char* buffer,
                           size_t capacity, size_t* size);

#ifdef __cplusplus
}
#endif
