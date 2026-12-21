// Globals every ka9q-radio program defines (libradio.a's multicast.c and iqinput.c read them), for the
// tests that have no main program of their own around them. Weak, so a test that includes dmrd.c or
// p25d.c keeps the daemon's own
// Copyright 2026, Matthew Kaufman, KA6SQG
int Verbose __attribute__((weak));
char const *App_path __attribute__((weak)) = "test";
