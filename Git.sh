gh auth switch --hostname github.com --user lukas-koenig-bosch;
cp ~/netrc_lko ~/.netrc;
git -c credential.helper= -c credential.helper='!gh auth git-credential' "${1:-push}";
cp ~/netrc_okl ~/.netrc;
gh auth switch --hostname github.com --user okl2abt_bosch;
