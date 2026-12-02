#ifdef SD_DEBUG
#define SD_PRINTF(...) printf(__VA_ARGS__)
#else
#define SD_PRINTF(...) ((void)0)
#endif
