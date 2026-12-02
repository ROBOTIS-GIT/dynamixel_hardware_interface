# Source archives

These archives contain the sources used to build this package. Each includes
its upstream Apache 2.0 license. CMake verifies the SHA-256 checksums before
extracting them. To reproduce the archives from the upstream checkouts, run the
following commands in this directory.

```sh
git -C "$core_checkout" archive --format=tar c2b108c70771951c7be4e7a63bf6a8896a665fbf |
  gzip -n > cyclo_core.tar.gz

git -C "$sdk_checkout" archive --format=tar 777b8d5b4c7af95afcaef9778ec4bfd2e28697a4 \
  LICENSE c++/src/dynamixel_sdk c++/include/dynamixel_sdk |
  gzip -n > dynamixel_sdk.tar.gz
```

The SDK archive contains the protocol library used by cyclo_core. Its vendor
build exports the target `cyclo_dynamixel_sdk::dynamixel_sdk`.
