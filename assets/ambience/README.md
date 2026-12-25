# Workshop field recordings

Both recordings are [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/). The bundled files use Freesound’s high-quality MP3 previews. No network connection or radio music is needed.

| File | Recording | Use |
| --- | --- | --- |
| [harbor.mp3](harbor.mp3) | [Harbor Ambience 1](https://freesound.org/people/clif_creates/sounds/254125/) by clif_creates | Marina del Rey: water, boats and rigging, full recording |
| [metalshop.mp3](metalshop.mp3) | [General Atmosphere of Metal Fabrication Workshop](https://freesound.org/people/iankath/sounds/189817/) by iankath | Brisbane: industrial workshop, approximately 1:15–2:30, cut at MP3 frame boundaries |

The mixer converts each recording to mono before positioning it in the scene. The loops overlap their last and first seconds to avoid clicks.

## Truck tires

The [tire effects](tires/) are separate from the field recordings above. They were generated with OpenAI Sound, edited into loops with 200 ms crossfades, and level-matched at 24 kHz, mono, 16-bit PCM. The audio worker shares the decoded loops across the four wheels. Each wheel has independent playback positions, playback rates, material gains and spatial filtering. Two additional voices reuse the water recording for launch and truck impacts. Fresh airborne spray controls their level, pitch and source position, separately from tire churn.

The rolling layers are asphalt, concrete, grass, dirt, gravel and rails. Wet pavement, mud, hard-surface skids, loose-surface slides and water spray blend with those layers as contact conditions change.

## Truck recovery

The [winch motor](winch-motor.wav) and [wire rope snap](winch-snap.wav) are separate effects generated with OpenAI Sound. The audio worker crossfades a loop from the steady part of the motor recording and changes playback speed and gain with drum speed and motor current. A break triggers the snap once, independently of the radio.
