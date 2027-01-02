# Truck equipment

## ADDED Requirements

### Requirement: Navigate the Vehicle Bay
The Vehicle Bay SHALL display two readable tabs labelled Vehicles and Customize truck bed, distinguish the active view and allow switching in either direction without applying a change.

#### Scenario: Inspect equipment and return
- **WHEN** a player opens the bay, selects customization and returns to Vehicles
- **THEN** both labels remain visible with separate click targets, including when there are no eligible trucks
- **AND** changing tabs neither spawns a vehicle nor changes a truck's equipment
