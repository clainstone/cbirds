# cbirds

A flock of birds in your terminal.

<p>
<a href="https://github.com/clainstone/cbirds/actions/workflows/tests.yml"><img src="https://github.com/clainstone/cbirds/actions/workflows/tests.yml/badge.svg" alt="tests"></a>
<a href="https://github.com/clainstone/cbirds/tags"><img src="https://img.shields.io/github/v/tag/clainstone/cbirds?sort=semver&label=version" alt="version"></a>
<a href="LICENSE"><img src="https://img.shields.io/github/license/clainstone/cbirds" alt="MIT license"></a>
<img src="https://img.shields.io/badge/C-99-00599C?logo=c&logoColor=white" alt="C99">
<img src="https://img.shields.io/badge/dependencies-none-brightgreen" alt="no dependencies">
<img src="https://img.shields.io/badge/platform-Linux%20%7C%20macOS-lightgrey" alt="Linux, macOS">
<a href="#terminals"><img src="https://img.shields.io/badge/sprites-Kitty%20%7C%20Ghostty-8A2BE2" alt="sprites in Kitty and Ghostty"></a>
<a href="https://github.com/agarrharr/awesome-cli-apps#screensavers"><img src="https://img.shields.io/badge/mentioned%20in-Awesome%20CLI%20Apps-FC60A8?logo=awesomelists&logoColor=white" alt="mentioned in Awesome CLI Apps"></a>
<a href="https://github.com/rothgar/awesome-tuis#screensavers"><img src="https://img.shields.io/badge/mentioned%20in-Awesome%20TUIs-FC60A8?logo=awesomelists&logoColor=white" alt="mentioned in Awesome TUIs"></a>
<a href="https://github.com/fosslife/awesome-ricing#show-off-scripts"><img src="https://img.shields.io/badge/mentioned%20in-Awesome%20Ricing-FC60A8?logo=awesomelists&logoColor=white" alt="mentioned in Awesome Ricing"></a>
</p>

<p align="center"><img src="docs/hero.gif" alt="A murmuration of a thousand birds in three dimensions, in red, yellow, green and blue: it stretches into a long band, splits in two, opens into a loose cloud and gathers again"></p>

<p align="center"><code>cbirds --render kitty --3d --color prism</code></p>

Craig Reynolds' boids, drawn in braille in any terminal, and as sprites over
the Kitty graphics protocol in Kitty and Ghostty. One C99 program, no
dependencies. Every clip on this page but the first was recorded by cbirds itself.

<table>
<tr>
<td width="50%"><img src="docs/hawks.gif" alt="Two scarlet hawks hunt an ice-blue flock, which parts around them and closes behind"></td>
<td width="50%"><img src="docs/flocks.gif" alt="Three flocks in gold, orange and red, each keeping to its own kind and crossing the others"></td>
</tr>
<tr>
<td align="center"><code>cbirds --render kitty --hawks 2 --color ice --speed 0</code></td>
<td align="center"><code>cbirds --render kitty --flocks 3 --color ember</code></td>
</tr>
<tr>
<td width="50%"><img src="docs/matrix.gif" alt="Matrix rain, as green birds with tails falling through the screen"></td>
<td width="50%"><img src="docs/depth.gif" alt="Two skies: birds with tails in front, smaller and dimmer birds drifting slower behind them"></td>
</tr>
<tr>
<td align="center"><code>cbirds --render kitty --matrix --speed 0</code></td>
<td align="center"><code>cbirds --render kitty --depth --trails --color ice</code></td>
</tr>
<tr>
<td width="50%"><img src="docs/code.gif" alt="Syntax-highlighted C, the three rules from boids.c: a wave from the middle lifts the letters, they fly as a flock, and each one lands back on the cell it left"></td>
<td width="50%"><img src="docs/dusk.gif" alt="A murmuration of two thousand birds at dusk, in three dimensions: those near the camera large and peach, those far from it small and indigo, and a stream of the nearest sweeps round in front of the camera before the flock folds back into one body"></td>
</tr>
<tr>
<td align="center"><code>pygmentize -f 16m -O style=monokai docs/rules.c | cbirds</code></td>
<td align="center"><code>cbirds --render kitty --3d --color dusk</code></td>
</tr>
<tr>
<td width="50%"><img src="docs/hello.gif" alt="Birds gather into the word HELLO, red through violet, and hover in their places while the rest of the flock wheels round it"></td>
<td width="50%"><img src="docs/seconds.gif" alt="The flock tells the time, 12:34:56, mint through to violet: the seconds tick as their birds hop over to the next digit, and at 12:35 the digit of the minute that changes lets go and other birds write the new one"></td>
</tr>
<tr>
<td align="center"><code>cbirds --render kitty --say "hello" --color prism</code></td>
<td align="center"><code>cbirds --render kitty --clock-at 12:34:56 --seconds --color aurora</code></td>
</tr>
<tr>
<td width="50%"><img src="docs/braille.gif" alt="The same flock and hawks in braille dots, as a terminal without a graphics protocol shows it"></td>
<td width="50%"><img src="docs/sextants.gif" alt="The flock in sextant blocks, as a text terminal with a font from 2020 or later shows it"></td>
</tr>
<tr>
<td align="center"><code>cbirds --render braille --hawks 2 --color ice</code></td>
<td align="center"><code>cbirds --render sextants --color acid --speed 2</code></td>
</tr>
</table>

## Install

### Homebrew

macOS and Linux. Shell completions are included.

<!-- test: brew-install -->
```
brew install clainstone/tap/cbirds
```

### MacPorts

macOS, from the [port](https://ports.macports.org/port/cbirds/).

```
sudo port install cbirds
```

### apt

Debian 12, Ubuntu 22.04 and later, on amd64 or arm64, from its
[apt repository](https://clainstone.com/apt).

<!-- test: apt-install -->
```
sudo apt install curl
curl -fsSL https://clainstone.com/apt/cbirds.gpg | sudo tee /etc/apt/keyrings/cbirds.gpg >/dev/null
echo "deb [signed-by=/etc/apt/keyrings/cbirds.gpg] https://clainstone.com/apt stable main" | sudo tee /etc/apt/sources.list.d/cbirds.list
sudo apt update
sudo apt install cbirds
```

The `.deb` files alone are on the
[release page](https://github.com/clainstone/cbirds/releases/latest).

### Nix flake

Linux on x86_64 and aarch64, macOS on Apple silicon. Options go after `--`.

```sh
nix run github:clainstone/cbirds
nix run github:clainstone/cbirds -- --render kitty --hawks 2 --color ice
```

### From source

Linux and macOS. You need a C compiler and `make`, nothing else.

```
git clone https://github.com/clainstone/cbirds
cd cbirds
make
sudo make install
```

This installs one file, `/usr/local/bin/cbirds`. To install in your home
without sudo, use `make install PREFIX="$HOME/.local"`. `make test` runs the
tests.

## Uninstall

### Homebrew

<!-- test: brew-uninstall -->
```
brew uninstall cbirds
brew untap clainstone/tap
```

### MacPorts

```
sudo port uninstall cbirds
```

### apt

The last two lines remove the repository as well.

<!-- test: apt-uninstall -->
```
sudo apt remove cbirds
sudo rm /etc/apt/sources.list.d/cbirds.list /etc/apt/keyrings/cbirds.gpg
sudo apt update
```

### From source

In the clone, with the same `PREFIX` used to install:

```
sudo make uninstall
```

## Use

```
cbirds                              a flock in braille, in your terminal's colours
cbirds --render sextants            bolder text cells
cbirds --render kitty               sprites, in Kitty or Ghostty
cbirds --hawks 2 --color ice        two hawks hunt the flock
cbirds --flocks 3 --color ember     three flocks that keep to their own kind
cbirds --3d                         a murmuration in three dimensions
cbirds --say "back in five"         the flock writes the text and holds it as a sign
cbirds --clock --seconds            the flock tells the time, HH:MM:SS
fastfetch | cbirds                  the letters of piped text fly, then land where they were
cbirds --text poem.txt              the same, from a file
cbirds --screensaver --clock        a lock screen, any key quits
cbirds --record flock.gif           a GIF, recorded without a terminal
cbirds --link                       one sky across several terminals
```

The colour ramps are `theme`, `ember`, `ice`, `acid`, `matrix`, `aurora`,
`prism`, `potion`, `dusk`, `ash`, `gta6` and `ink`.

`--link` joins every window started with it into one row, in the order they
were started. Birds that leave one window by a side edge enter the next.

`--record` writes a GIF, or an [asciinema](https://asciinema.org) recording if
the file name ends in `.cast`. The commands behind the clips on this page are
in [docs/README.md](docs/README.md).

For tmux, `set -g lock-command "cbirds --screensaver --clock"` makes it the
lock screen.

### Keys

| key | | key | |
|---|---|---|---|
| `h` | the panel of sliders | `q` | quit |
| `Space` | pause | `.` | one frame |
| `+` `-` | more birds, fewer | `k` `K` | one hawk more, one fewer |
| `e` | tails | `Tab` | next preset |
| `0` | back to the defaults | `Enter` | with text: letters off, or home |

The sliders move with `b` `s` `a` `t` `p` `v`: lowercase lowers, uppercase
raises. The mouse pointer scatters the birds it reaches.

## Terminals

Braille is the default and works in every terminal. `--render sextants` and
`--render blocks` are bolder text versions. Sextants need a font from 2020 or
later, blocks work everywhere. Text modes never paint the background, so the
flock wears your theme.

`--render kitty` draws sprites over the Kitty graphics protocol. It is made
for **Kitty** and **Ghostty**. Other terminals that answer for the protocol
(WezTerm, Konsole, iTerm2, Warp, Rio) draw it wrong, and inside tmux the
sprites never reach the terminal.

## Options

The main ones. `cbirds --help` lists them all.

```
  -n, --birds COUNT             how many birds (default 800)
  -s, --size PIXELS             sprite size in pixels (default 30)
  -g, --flocks COUNT            flocks that keep to their own kind (default 1)
  -k, --hawks COUNT             predators hunting the flock (default 0)
      --preset NAME             murmuration, swarm, storm
      --seed N                  the same seed gives the same flock
  -c, --color RAMP              theme, ember, ice, acid, matrix, aurora, prism, potion, dusk, ash, gta6, ink
      --shape NAME              bird, arrow, plane, dot
      --sprite FILE             a PNG you supply, kept in its own colours
  -e, --trails                  faint tails behind the flock
      --depth                   a second sky further off: smaller, slower, dimmer birds
      --3d                      a murmuration in three dimensions
  -l, --panel                   the sliders in the corner from the start; h toggles them
      --render HOW              braille by default; sextants, blocks, or kitty in Kitty and Ghostty
      --say TEXT                the flock writes TEXT and holds it as a sign
      --clock                   the flock tells the time, HH:MM, in local time
      --seconds                 the clock shows the seconds too, HH:MM:SS
      --picture FILE            the flock draws a PNG, in its colours unless --color is given
      --matrix                  it is raining birds
      --text FILE               a file whose letters take flight; text piped in does the same
      --record FILE             record a GIF, or a .cast for asciinema, with no terminal, and quit
      --record-seconds SECONDS  how long the recording runs (default 6, 34 for text)
      --snapshot FILE           write the last frame as a PNG
      --screensaver             quit at once on any key, click or movement, for tmux's lock-command
      --link                    share one sky with other cbirds --link windows
      --completion SHELL        completions for bash, zsh or fish
```

## How it works

Each bird sees only its neighbours and follows three rules: keep your
distance, fly the way they fly, drift towards their middle. A fourth pull
keeps it away from the edges, and a limit on how far it can turn in one frame
gives the flock its curved fronts. In `--3d` a bird heeds its seven nearest
neighbours and a roost calls it home.

The bird is one PNG compiled into the binary, rotated and tinted at startup.
Neighbours are found with a grid. The PNG, GIF and DEFLATE code is in the
repository, with no zlib, libpng or ncurses. `cbirds --bench 300` prints the
timings on your machine.

## Credits

The model is from Craig Reynolds' *Flocks, Herds, and Schools: A Distributed
Behavioral Model*, SIGGRAPH 1987. His page on boids is at
[red3d.com/cwr/boids](https://www.red3d.com/cwr/boids/). The Kitty graphics
protocol is documented at
[sw.kovidgoyal.net/kitty/graphics-protocol](https://sw.kovidgoyal.net/kitty/graphics-protocol/).

`--3d` follows Ballerini and others, *Interaction ruling animal collective
behavior depends on topological rather than metric distance: Evidence from a
field study*, PNAS, 2008, for whom a bird heeds, and Hildenbrandt, Carere and
Hemelrijk, *Self-organized aerial displays of thousands of starlings: a model*,
Behavioral Ecology, 2010, for the roost and the banking.

## License

MIT. See [LICENSE](LICENSE).
