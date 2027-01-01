#pragma once
#include "app/audio_preferences.hpp"
#include "app/edit_history.hpp"
#include "app/performance_run.hpp"
#include "world/planet_world.hpp"

namespace SimulatorSandbox {

namespace workshops {
// Keep hardware and live tuning local. The mixer, mute, audio device and
// sample rate remain application-wide even when the receiver changes.
struct Radio {
    bool live = false, powered = false;
    float volume = WorkshopPower{}.volume;
    workshop_radio::Tuning tuning;
    workshop_radio::Location location;

    static Radio from(const AudioPreferences& p) {
        return {p.live,p.powered,p.radioVolume,p.tuning,p.location};
    }
    void apply(AudioPreferences& p) const {
        p.live=live;
        p.powered=powered;
        p.radioVolume=volume;
        p.tuning=tuning;
        p.location=location;
    }
    static Radio preset(std::size_t site) {
        const auto coord=world::workshopLocation(site).coordinate;
        Radio r;
        r.location={coord.latitude_deg,coord.longitude_deg};
        // Six local broadcasts; vary both band memories and cabinet volume.
        // Leave online tuning unclaimed so the first scan picks a nearby station.
        r.tuning.useFM[0]=site%2!=0;
        r.tuning.frequency[0][0]=float(workshop_radio::am.local[(1+site/2)%3]);
        r.tuning.frequency[0][1]=float(workshop_radio::fm.local[(site/2+1)%3]);
        // The seventh receiver is slightly off the centre of the 950 kHz
        // carrier, still well inside its 33 kHz reception width.
        if (site==6) r.tuning.frequency[0][0]=955.f;
        r.volume=.7f-.035f*float(site);
        return r;
    }
};

// The active stand alone owns running workers. Store the stopped engine
// itself, not just its XML name: fuel, ignition and custom builds survive.
struct Stand {
    std::size_t engineIndex;
    engine_document::Document profile;
    propeller_controls::Setup reference;
    engine_editor::Panel editor;
    engine_editor::EditHistory history;
    CombustionEngine<float> engine;
    std::vector<engine_schematic::CardEdit> drawing;
    bool paused = false, failed = false;
    bool stockDrawing = true;
    Atmosphere air;
    performance::Run capture;
    WorkshopPower power;
    Radio radio;

    Stand(std::size_t index,engine_document::Document document,Radio receiver)
        :engineIndex(index),profile(std::move(document)),reference(profile),editor(profile.design,profile.physical),
         drawing(profile.drawing),radio(std::move(receiver)) {
        power.volume=radio.volume;
    }
};

inline std::size_t defaultEngine(std::size_t home, std::size_t site) {
    static_assert(engine_document::stockNames.size() >= world::workshopLocations.size());
    return (home+site)%engine_document::stockNames.size();
}
}

} // namespace SimulatorSandbox
