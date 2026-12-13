# Original GCOPTER headers

Files in gcopter/ are unchanged copies from the default branch of
[ZJU-FAST-Lab/GCOPTER](https://github.com/ZJU-FAST-Lab/GCOPTER), directory
`gcopter/include/gcopter/`. LICENSE comes from the project root. The list in
blobs.txt identifies each file by its original Git blob SHA-1. Validate from
this directory with

```bash
while read -r hash path; do test "$(git hash-object "$path")" = "$hash" || exit 1; done < blobs.txt
```

This experiment calls the upstream GCOPTER_PolytopeSFC and MINCO_S3NU solvers.
The simple known gate corridors, parameter choices, integration, and scoring
are local adaptations. See reference.cpp and the course report. This is not a
run of the upstream mapping or corridor generation stack.
