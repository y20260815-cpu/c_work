#ifndef RCUTILS__ALLOCATOR_H_
#define RCUTILS__ALLOCATOR_H_

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rcutils_allocator_t {
  void * (*allocate)(size_t size, void * state);
  void * (*reallocate)(void * pointer, size_t size, void * state);
  void (*deallocate)(void * pointer, void * state);
  void * state;
} rcutils_allocator_t;

/* Minimal prototypes expected by rcl wrappers. Implementations are
   expected to be provided in the libmicroros.a that we link. */
rcutils_allocator_t rcutils_get_default_allocator(void);
void * rcutils_reallocf(void * pointer, size_t size, rcutils_allocator_t allocator);

/* Lightweight macros to avoid build-time failures when checking allocators. */
#ifndef RCUTILS_CHECK_ALLOCATOR
#define RCUTILS_CHECK_ALLOCATOR(allocator, fail_statement) (void)0
#endif

#ifndef RCUTILS_CHECK_ALLOCATOR_WITH_MSG
#define RCUTILS_CHECK_ALLOCATOR_WITH_MSG(allocator, msg, fail_statement) (void)0
#endif

#ifdef __cplusplus
}
#endif

#endif /* RCUTILS__ALLOCATOR_H_ */