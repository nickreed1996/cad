# The C API: `include/cad/cad.h`

Design note for SPEC §10 ("C API") and D-002 (M6: "the C11 API over build, names, export").
Status: phase 1 tasks written (see the end).

## Why and what
A C ABI is stable across compilers and every language can call it, so a front end (any language) or
a script binds to the kernel through it. Phase 1 covers what the CLI already does for one part:
build it from source text, read its face names and volume, export it. Later phases add the checks,
the diff and the history.

## Shape (D-002: opaque handles, plain structs, explicit error codes)
```c
typedef struct cad_part cad_part;            /* opaque: one built part */

typedef enum cad_status {
  CAD_OK = 0, CAD_PARSE_ERROR = 1, CAD_NOT_A_PART = 2, CAD_BUILD_ERROR = 3, CAD_MESH_ERROR = 4,
  CAD_EXPORT_ERROR = 5, CAD_BAD_ARGUMENT = 6, CAD_BUFFER_TOO_SMALL = 7
} cad_status;

typedef enum cad_format { CAD_FORMAT_STEP = 0, CAD_FORMAT_STL = 1, CAD_FORMAT_3MF = 2, CAD_FORMAT_OBJ = 3 } cad_format;

const char* cad_version(void);
cad_status  cad_part_build(const char* source, size_t length, const char* file_name,
                           cad_part** out, char* message, size_t capacity);
void        cad_part_free(cad_part* part);
const char* cad_part_name(const cad_part* part);
size_t      cad_part_face_count(const cad_part* part);
const char* cad_part_face_name(const cad_part* part, size_t index);
cad_status  cad_part_volume(const cad_part* part, double* volume);
cad_status  cad_part_export(const cad_part* part, cad_format format,
                            unsigned char* buffer, size_t capacity, size_t* size);
```
- **Ownership.** A part is created by cad_part_build and freed by cad_part_free (NULL is allowed and
  does nothing). Strings returned by the part (name, face names) live as long as the part; the caller
  never frees them. cad_version's string is static.
- **Errors.** Every fallible call returns a cad_status. A failed build fills `message` (when it is not
  NULL and capacity > 0) with the same line `cad build` prints, without the trailing newline,
  truncated to capacity - 1 bytes and always NUL-terminated; `*out` is NULL.
- **Buffers.** Export writes into caller memory: buffer NULL asks for the size only (`*size`, CAD_OK);
  a buffer smaller than the file gives CAD_BUFFER_TOO_SMALL with `*size` set and nothing written;
  otherwise the bytes are copied and `*size` is their count. No allocation crosses the boundary.
- **Exceptions.** None cross the boundary: the kernel returns expected failures as values, and out of
  memory terminates (D-002).
- **Determinism.** The same source gives the same part, names, volume and bytes (D-004), the same as
  the CLI: the API calls the same functions (model/build_report.hpp, mesh/part_mesh.hpp,
  io/step_part.hpp and the mesh writers).
- **Layering.** cad/api is rank 8: it may use everything below it but not cli (rank 9). T-189 moved
  the build error line and the part mesh down from cli for that.

## Phase 1 tasks
1. T-189: build_error_line and part_mesh moved from cli to model and mesh.
2. T-190 `include/cad/cad.h` and `src/cad/api/cad.cpp`: version, build, free, name, faces, volume,
   export; tested from C (tests/unit/api/cad_c_test.c, compiled as C11).
