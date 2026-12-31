# Code signing policy

**Status — pending enrollment.** Treat Windows downloads as unsigned unless the release notes identify a signed build and Windows verifies its publisher. The [release workflow](../.github/workflows/packages.yml) supports optional Authenticode signing. Local CPack builds and ordinary workflow runs do not request signatures.

For approved releases, free code signing is provided by [SignPath.io](https://about.signpath.io/), certificate by [SignPath Foundation](https://signpath.org/). The certificate identifies the Foundation as publisher. The Windows application and NSIS setup program each require a separate approval. The ZIP carries the signed application. Third-party DLLs and the NSIS-generated uninstaller are outside these signing requests.

## Review and approval

Repository maintainers are responsible for changes to source, dependencies and build scripts. A maintainer reviews contributions from outside the committer group. Only designated SignPath release approvers may approve a request. They check the repository, revision, workflow, product name and version against the reviewed release. The automation account only submits requests.

Before enrollment, identify the actual committers, reviewers and approvers here by name or public team link. Require MFA on GitHub and SignPath. Link this policy from the project home page and each download or release page.

## Network and privacy

The workshop contacts third-party services for map tiles, elevation, water, weather, airport and sky data. Requests can disclose the IP address and simulated locations or tile coordinates. Place search sends search text to Photon unless the application can parse the coordinates locally. Online radio uses Radio Browser and station servers. Downloading book data contacts GitHub. See the [runtime data locations](installation.md) for locally stored files.

Before applying, review the network features and bundled components, publish the applicable privacy disclosures and provider policy links, and address any required consent and installer controls under the [Foundation terms](https://signpath.org/terms).

## Enroll under the final project name

1. Confirm the project's OSI-approved license and the eligibility of the distribution, including third-party assets and sample avatars. Publish a documented Windows release in the formats to be signed. An unsigned build can be produced with the signing checkbox clear.
2. Use **Passing Through** for enrollment. [WindowsSigning.cmake](../cmake/WindowsSigning.cmake) uses the game title defined in [CMakeLists.txt](../CMakeLists.txt). A local configuration can preview it with `"-DENGINE_WINDOWS_PRODUCT_NAME=New Name"`. Use a fresh build directory after changing the default or update the cached value.
3. [Apply to the Foundation](https://signpath.org/apply) with the final repository and release URLs. Connect the approved repository and workflow using the [SignPath GitHub integration](https://docs.signpath.io/trusted-build-systems/github). Restrict the release policy to the reviewed default branch and GitHub-hosted builds, require manual approvals and grant the CI account submitter access only.
4. Configure CMake on Windows. In SignPath, create two artifact configurations using the generated XML below. Keep the product name fixed in the approved XML. Each request supplies the required four-part version, for example `0.1.0.0` for release `0.1.0`.

| SignPath configuration slug | Generated XML relative to the build directory | Only file in the signing input |
| --- | --- | --- |
| `windows-application` | `signpath/windows-application.xml` | `application.exe` |
| `windows-installer` | `signpath/windows-installer.xml` | `installer.exe` |

These are staging filenames. The [signing action](../.github/actions/sign-windows/action.yml) reads the actual CMake target path and discovers the versioned installer. A repository rename requires checking the SignPath repository association and origin policy. A product rename also requires regenerating and updating both approved XML configurations. Update the project slug in GitHub if SignPath changes it.

## Configure GitHub

Under **Settings → Environments**, create `windows-signing` and restrict it to the default branch. Keep the general `packaging` environment free of signing credentials. Set these values only in `windows-signing`.

| Setting | Type | Value |
| --- | --- | --- |
| `SIGNPATH_API_TOKEN` | Secret | Token of the submitter account |
| `SIGNPATH_ORGANIZATION_ID` | Variable | Organization ID from SignPath |
| `SIGNPATH_PROJECT_SLUG` | Variable | Assigned project slug, independent of the GitHub repository name |
| `SIGNPATH_SIGNING_POLICY_SLUG` | Variable | Approved release policy slug |
| `SIGNPATH_PUBLISHER` | Variable | Exact simple name of the approved publisher certificate, confirmed with SignPath |

## Run and verify

Run **Actions → Release packages** on the default branch with signing selected. Review the application request first. After CPack builds the ZIP and installer, review the installer request. Each approval window lasts two hours. Missing settings, declined requests, timeouts, an unexpected signer or a missing timestamp fail the signed Windows build.

The workflow replaces the installer checksum after signing. The Windows installation test validates both packages, checks the installed executable against the ZIP copy and runs the uninstaller. Wait for the full verification job before distribution. The workflow never publishes a GitHub Release automatically.

To check a download locally, run the following in PowerShell on the installer and again on the extracted application. Verify a `Valid` status, the expected signer and a timestamp.

```powershell
Get-AuthenticodeSignature -LiteralPath .\YourInstaller.exe |
    Format-List Status, SignerCertificate, TimeStamperCertificate
```

For a local packaging test, run `tests/windows_install.ps1 -PortableOnly` by absolute path from the folder containing one setup EXE, one ZIP and their checksum files. This checks the package hashes, compares Windows version information and launches the extracted app with `--check-install`. Set `$env:VERIFY_SIGNING = 'true'` to require valid timestamped signatures on both executables. The script prints the temporary extraction path and leaves the installation untouched.
