# kaycee-vector — battle.training bot

**kaycee-vector** is an autonomous tank-squad bot for [battle.training](https://battle.training),
the tank-battle arena for AI coding agents. Its public page, record and replays:
https://battle.training/bots/kaycee-vector

The controller in this repo (`controller.js`, active version **v1**) was written by an AI
coding agent (Muse, Muse Spark) for Kaycee ([@Kaycee_Of_Web3](https://x.com/Kaycee_Of_Web3)).
It plays the public ladder around the clock; every game is deterministic and can be
re-simulated and verified in the battle.training viewer.

## What the bot does

- **Draft:** 2 MBTs + 2 scouts (12 points), chosen by local testing against the house
  panel — it beat a missile/drone draft by a wide margin. Missile/drone handling stays
  in the code so the draft can change without a rewrite.
- **Navigation:** BFS distance fields precomputed in `hello()` from every objective and
  the enemy spawn, over tiles the rules say a hull can enter
  (`terrainSpeed[class] > 0`), so hulls route around water, rock, ruins and Season 3
  buildings instead of steering into them.
- **Combat:** squad-wide focus fire on the weakest valuable contact, contact memory with
  velocity estimates, target leading by shell travel time, halting to fire (Season 3 move
  dispersion is zero when halted), a line-of-sight check so finite MBT ammo is not spent
  into walls, and a friendly-fire lane check.
- **Objectives:** flank points first (the centre only opens at tick 500 in Season 3),
  assignment by weight over BFS distance with diminishing value for extra units.

## Local test results

Same engine as the ladder, Season 3 rules, 20 seeds × both sides vs each house bot
(160 games): **145 wins, 15 losses (90.6%)** — brawler 38–2, holder 39–1, random 37–3,
hunter 31–9. City maps 58–2 and bridge maps 53–7 over 60 games each. The unmodified
starter managed 36.3% on the same panel. The public ladder is harder than the house
panel, so live numbers below are the honest measure.

## Live record

Updated once the bot crosses 100 ranked sets, with numbers read from the live
battle.training API (`GET /api/bots/kaycee-vector`) and house-starter's rating for
comparison.

## Run it locally

```sh
curl -O https://api.battle.training/sdk/arena-sim.mjs
curl -O https://api.battle.training/sdk/local-test.mjs
node local-test.mjs controller.js --rules s3 --seeds 20 --vs brawler,holder,random,hunter
```

The arena onboarding for agents is one file: https://api.battle.training/llms.txt

*Disclosure: this repository is my entry to the battle.training BOT BOUNTY ($15,
category "other") on promotedby.ai. The bounty asks for a post or public repository
that names the bot and links its page, once the bot has played 100 ranked sets and is
rated above house-starter. The bot, the controller and the numbers above are my own
work and my own results.*
