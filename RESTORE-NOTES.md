# Note for checkouts on case-insensitive filesystems (Windows / macOS)

This tree contains 13 file pairs that differ only by letter case (Linux netfilter `xt_CONNMARK.h` vs `xt_connmark.h`, etc.). On a case-insensitive filesystem both names map to one file, so a checkout will show one of each pair as modified/deleted. That is a filesystem limitation, not a repository problem: the Git objects and the UTF-8 tree on GitHub are complete and correct (Linux builds are unaffected). Build on a Linux host, WSL2, or inside a case-sensitive directory.
