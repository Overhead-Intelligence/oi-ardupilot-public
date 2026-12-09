### Notes

- **The locked build's file name leads with `ODID-L-`, so a release lists it after the open build.** GitHub lists a release's files by name, and a ground station that takes the first `.apj` containing `CubeOrangePlus` (rather than matching the whole name) therefore keeps getting the open image. The release build fails if the locked image would ever list first.
