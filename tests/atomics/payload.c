/* Reuse SMP's BPMP power sequence, bounded wait and failure diagnostics.
 * The A57 guest prints its own success marker before completing MAIL[0]. */
#include "../smp/payload.c"
