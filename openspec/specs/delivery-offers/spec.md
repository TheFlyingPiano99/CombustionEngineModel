# delivery-offers Specification

## Purpose

Give each hangar a changing supply of local delivery offers from recognisable residents with believable reasons to send packages.

## Requirements

### Requirement: Generate residents and parcels from editable content
The simulator SHALL generate new residents and jobs on demand from a shipped XML catalogue with varied given names, surnames, occupations, goods, gifts, portrait options, address parts and text. It SHALL allow new combinations beyond a fixed roster of people or contracts.

#### Scenario: Expand the local population
- **WHEN** generation requests more residents than there are given names
- **THEN** it continues producing distinct identities with composed names, appearances and occupations
- **AND** adding a valid occupation and its goods to XML makes them eligible on the next launch without recompilation

#### Scenario: A catalogue entry references unknown goods
- **WHEN** an occupation references a missing package
- **THEN** validation identifies the bad reference and no broken notice is posted
- **AND** existing accepted papers retain their contents

### Requirement: Keep a resident's identity and home
Each resident SHALL keep one name, sex, procedurally generated Studio Ghibli-inspired portrait, occupation, residential address, geographic stop and individual payment multiplier across contracts, roles, hangars and runs.

#### Scenario: Recognise a returning customer
- **WHEN** a former recipient later sends a parcel after a restart
- **THEN** the former destination is the new pickup address and location
- **AND** the same person appears with the same portrait, name, job and rate

### Requirement: Choose appropriate packages
Work parcels SHALL reflect the sender's occupation. Relatives SHALL share a surname and be eligible for personal parcels and gifts. Some distinct pairs of unrelated residents of opposite sex SHALL have a lasting mutual romantic relationship and be eligible to send affectionate gifts in either direction.

#### Scenario: Generate a trade delivery
- **WHEN** a baker sends a work parcel
- **THEN** the parcel and description match goods from the baker's trade

#### Scenario: Generate personal deliveries
- **WHEN** a family pair, a romantic pair and two unrelated strangers generate jobs
- **THEN** the family can exchange personal gifts under the shared surname and the couple can exchange gifts with affectionate notes
- **AND** neither relatives nor strangers receive romantic text and nobody sends a parcel to themselves

### Requirement: Offer reachable local work
A new notice SHALL use distinct, truck-accessible pickup and delivery boxes within the advertising hangar's configured local range. A legal road path must exist from hangar access to pickup and from pickup to delivery.

#### Scenario: Exclude inaccessible stops
- **WHEN** a candidate lies beyond the limit, across a disconnected river bank, in water or on a site too small for the truck
- **THEN** the board excludes it even if the two homes appear close together

#### Scenario: Await usable roads
- **WHEN** available map coverage cannot establish a valid job
- **THEN** the board leaves the space vacant and retries when coverage improves without blocking play

### Requirement: Quote road distance at the sender's rate
Each offer SHALL display the length of the shortest permitted pickup-to-delivery road path and promise a positive amount at the common distance rate times the sender's fixed multiplier in the range 0.90 to 1.10. The price SHALL exclude the trip to pickup and remain fixed once offered.

#### Scenario: Price a detour
- **WHEN** the homes are 500 m apart across a river and the shortest legal crossing makes the trip 2 km
- **THEN** the notice quotes 2 km and prices that distance even if the pickup is 1 km from the hangar
- **AND** driving farther or discovering another crossing after acceptance leaves the promise unchanged

#### Scenario: Compare two senders
- **WHEN** two senders with different multipliers each offer the same 2 km trip at a base rate of ten currency units per km
- **THEN** multipliers of 0.95 and 1.05 yield 19 and 21 units respectively and remain the same for later jobs
