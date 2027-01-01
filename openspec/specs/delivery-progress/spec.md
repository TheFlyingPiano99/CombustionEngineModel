# delivery-progress Specification

## Purpose

Connect acceptance, loading, delivery and payment so the player can resume work and receive the promised reward exactly once.

## Requirements

### Requirement: Load one physical parcel
The simulator SHALL automatically load one wooden crate for an accepted pickup when the player's truck is stationary inside the designated box with its parking brake engaged and there is room on the bed.

#### Scenario: Park to collect
- **WHEN** the player stops fully inside the pickup area and sets the parking brake
- **THEN** the assigned crate appears resting on the rear bed clear of existing loads and the paper advances to delivery
- **AND** waiting, toggling the brake, losing the load or returning later cannot create a second crate

#### Scenario: Fail a loading condition
- **WHEN** the truck is moving, partly outside, held by the service brake alone, at an unaccepted pickup or lacks space
- **THEN** no crate is created and the job does not advance
- **AND** a full bed leaves the pickup available once space is cleared

### Requirement: Speak with both clients
The sender at pickup and the recipient at delivery SHALL address the player using the existing engineer dialogue presentation, letter reveal, speech cues, dismissal controls and portrait position. Each speaker SHALL use their own generated portrait and contract-specific lines.

#### Scenario: Meet each party
- **WHEN** the player arrives at the current pickup and later at the active destination
- **THEN** the sender introduces the parcel and the recipient speaks about receiving it in their respective locations
- **AND** lingering in the box does not loop the conversation and skipping it cannot block or repeat a handover

### Requirement: Complete and replenish
The matching crate settling inside its delivery box SHALL complete the job once, credit the exact promised amount, retire the paper and crate, clear guidance and release a place on the originating board for a newly generated, distinct job. Completed tasks SHALL never be advertised again.

#### Scenario: Deliver the correct crate
- **WHEN** the crate comes to rest inside the destination, whether carried or recovered onto the ground
- **THEN** payment and cleanup occur together even if the player subsequently switches vehicle or restarts
- **AND** the replacement differs in actual assignment from the completed notice even when a client returns

#### Scenario: Arrive without the parcel
- **WHEN** an empty truck, another job's crate or a passing load enters the destination box
- **THEN** the job remains active and pays nothing

### Requirement: Restore a resigned job
Confirmed resignation SHALL remove the paper, its guidance and any associated crate without payment and restore the same offer to its original board with its original terms.

#### Scenario: Cancel after losing a crate
- **WHEN** the player confirms resignation after the crate fell into the water
- **THEN** the floating crate disappears and the same notice is available again even after restart
- **AND** reaccepting starts at pickup and the previous attempt cannot pay out

### Requirement: Keep a discreet wallet
The player SHALL have one persisted balance in a fictional Belle Époque European currency. The balance SHALL be visible throughout inventory item selection. Outside selection it SHALL appear only during a brief slide-in from the right on receipt or spending.

#### Scenario: Earn and spend
- **WHEN** the player earns money and subsequently spends some
- **THEN** each successful transaction briefly shows the updated balance from the right and it withdraws automatically outside item selection
- **AND** the next visit to the selector shows the correct total without duplicate displays

#### Scenario: Browse a paper
- **WHEN** the player inspects a contract or drives without a recent transaction
- **THEN** the balance is hidden and the promised price remains readable on the paper

### Requirement: Resume delivery progress
The simulator SHALL preserve accepted papers, original terms, identities, boards, tracking, pickup state, crate locations, completed jobs and wallet across runs and hangar changes. Recovery SHALL never publish a partial handover or issue duplicate money or cargo.

#### Scenario: Restore two phases
- **WHEN** the player quits with one pickup pending and another crate away from the player
- **THEN** both papers reopen at their respective phases with correct pins, exactly one recoverable crate and unchanged balance
- **AND** a carrier missing from the new session cannot strand the contract or reset the pickup

#### Scenario: Interrupt a payment
- **WHEN** saving is interrupted at completion
- **THEN** recovery yields either the unpaid active delivery with its crate or the completed delivery with one payment and no crate
- **AND** retrying cannot double the credit

#### Scenario: Upgrade from a previous installation
- **WHEN** a player first starts without delivery data
- **THEN** the wallet starts at zero, no jobs are accepted and existing items and player data remain intact
