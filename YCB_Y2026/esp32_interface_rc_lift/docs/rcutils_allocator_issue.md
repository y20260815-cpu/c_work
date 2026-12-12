Title: rcutils default allocator crash on esp32 (StoreProhibited)

Summary
-------
When calling `rcl_get_default_allocator()` on an esp32 (Arduino/PlatformIO) build, the function can lead to a StoreProhibited exception (EXCVADDR=0x0) indicating a NULL pointer write within rcutils default allocator initialization. This causes immediate core panic during RosBridge initialization.

Reproduction steps
------------------
1. Build the project with micro-ROS / rcutils linked as local component under PlatformIO.
2. Instantiate RosBridge and call `initialize()` which calls `rcl_get_default_allocator()`.
3. Observe `StoreProhibited` crash during allocator retrieval.

Findings
--------
- The crash maps to `rcutils_get_default_allocator` in the backtrace.
- Adding debug shows heap size is sufficient (~230KB free) so simple OOM appears unlikely.
- As a pragmatic workaround, injecting a local fallback allocator (wrapping malloc/free) prevents immediate crash and allows the system to continue to transport initialization.

Suggested fix
-------------
- Guard `rcutils_get_default_allocator()` to ensure returned allocator has valid function pointers before use (e.g., check `rcutils_allocator_is_valid()` and return properly zero-initialized allocator or error).
- Add defensive checks in higher-level code (`rcl_get_default_allocator()` call sites) to validate allocator before dereferencing.
- Consider improving rcutils default init to avoid returning partially-initialized structs in constrained environments.

Patch
-----
Proposed local patch (RosBridge):
- On allocator retrieval failure/invalid allocator, fall back to a local allocator using malloc/free.
- Add logging to make failure visible.

Result
------
- Applying local fallback allocator avoided immediate panic and allowed RosBridge to proceed to transport open/close and attempt agent connection.

Next steps
----------
- Create a minimal reproducible test case demonstrating `rcutils_get_default_allocator()` returning invalid allocator.
- Open an issue in rcutils/micro-ROS repo with logs and suggested defensive checks.
- Optionally prepare PR to rcutils adding a runtime check and documented behavior on constrained platforms.

Contact
-------
If you want, I can prepare the PR/issue text and a minimal test harness; say the word and I'll draft it.