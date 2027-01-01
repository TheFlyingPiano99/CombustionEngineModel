#include "editor/engine_document.hpp"
#include <boost/pfr/core_name.hpp>
#include <magic_enum/magic_enum.hpp>
#include <pugixml.hpp>
#include <charconv>
#include <fstream>
#include <limits>
#include <type_traits>

namespace SimulatorSandbox {

namespace engine_document {
namespace {
    // One visitor for both directions: new component fields cannot silently
    // disappear on save or get their C++ initializer on load.
    template<class T> constexpr bool scalar = std::is_arithmetic_v<T> || std::is_enum_v<T>
                                          || std::is_same_v<T, std::string>;

    template<bool reading, class Value>
    void field(pugi::xml_node parent, const char* name, Value& value) {
        using T = std::remove_const_t<Value>;
        const auto invalid = [&] { throw std::invalid_argument(std::string("Invalid engine XML: ") + name); };
        if constexpr (scalar<T>) {
            if constexpr (reading) {
                const auto attribute = parent.attribute(name);
                if (!attribute) invalid();
                const std::string_view text = attribute.value();
                if constexpr (std::is_same_v<T, std::string>) {
                    if (text.size() > (std::string_view(name) == "pngHex" ? 4 * 1024 * 1024 : 256)) invalid();
                    value = text;
                } else if constexpr (std::is_enum_v<T>) {
                    const auto id = magic_enum::enum_cast<T>(text);
                    if (!id) invalid();
                    value = *id;
                } else if constexpr (std::is_same_v<T, bool>) {
                    if (text != "true" && text != "false") invalid();
                    value = text == "true";
                } else {
                    const auto end = text.data() + text.size();
                    const auto result = std::from_chars(text.data(), end, value);
                    if (result.ec != std::errc{} || result.ptr != end || !std::isfinite(double(value))) invalid();
                }
            } else {
                auto attribute = parent.append_attribute(name);
                if constexpr (std::is_same_v<T, std::string>) attribute = value.c_str();
                else if constexpr (std::is_enum_v<T>) attribute = std::string(magic_enum::enum_name(value)).c_str();
                else if constexpr (std::is_same_v<T, bool>) attribute = value;
                else {
                    char buffer[64];
                    const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
                    if (result.ec != std::errc{}) invalid();
                    attribute.set_value(buffer, std::size_t(result.ptr - buffer));
                }
            }
        } else {
            auto node = reading ? parent.child(name) : parent.append_child(name);
            if (!node || (reading && node.next_sibling(name))) invalid();
            if constexpr (requires(T v) { v.has_value(); }) {
                if constexpr (reading) {
                    if (node.attribute("absent")) {
                        if (std::string_view(node.attribute("absent").value()) != "true" || node.first_child()) invalid();
                        value.reset();
                    } else field<true>(node, "value", value.emplace());
                } else if (value) field<false>(node, "value", *value);
                else node.append_attribute("absent") = true;
            } else if constexpr (requires(T v) { v.begin(); v.end(); }) {
                if constexpr (reading) {
                    std::size_t i = 0;
                    for (auto item : node.children()) {
                        if (std::string_view(item.name()) != "item" || i >= 4096) invalid();
                        if constexpr (requires { value.emplace_back(); }) value.emplace_back();
                        if (i >= value.size()) invalid();
                        field<true>(item, "value", value[i++]);
                    }
                    if (i != value.size()) invalid();
                } else {
                    for (auto& entry : value) field<false>(node.append_child("item"), "value", entry);
                }
            } else {
                boost::pfr::for_each_field_with_name(value, [&](std::string_view key, auto& member) {
                    if constexpr (std::is_same_v<std::remove_cvref_t<decltype(member)>, std::shared_ptr<const MeasuredAssembly>>) {
                        // Sibling of the live assembly, not part of its solver state.
                        return;
                    } else {
                        if constexpr (std::is_same_v<T, PipeRoute<float>> || std::is_same_v<T, PipeRoute<double>>)
                            if (key == "wallThickness_m") return; // derived from physical inputs at assembly
                        // Lift remains a scalar attribute on legacy cams.
                        // An omitted lift requests a traceable design estimate.
                        if constexpr (std::is_same_v<T, Document::Cam> || std::is_same_v<T, BasicDocument<double>::Cam>) {
                            if constexpr (requires { member.has_value(); }) {
                                if constexpr (reading) {
                                    if (node.attribute(key.data())) field<true>(node, key.data(), member.emplace());
                                } else if (member) field<false>(node, key.data(), *member);
                                return;
                            }
                        }
                        if constexpr (reading) {
                            if (key == "diesel" && !node.child("diesel")) return;
                            if ((key == "densityCompensated" || key == "fullBoost_kPa" || key == "boostDatum_kPa"
                                 || key == "forkBank" || key == "gasWallRate_per_s" || key == "pinionTeeth" || key == "drivenTeeth" || key == "additionalAdvance_rad"
                                 || key == "fullAdvanceThrottle" || key == "permanentDrive" || key == "steamSeparator"
                                 || key == "capGauge_Pa" || key == "pullDuration_s" || key == "socketedWood" || key == "camRow" || key == "stageCount" || key == "fixedDrive" || key == "knuckleRadius_m"
                                 || key == "exhaustWidth_m" || key == "exhaustEdgeDrop") && !node.attribute(key.data())) return;
                            if ((key == "coolingLoop" || key == "ignitionLeads" || key == "chargeCooling" || key == "exhaustPort" || key == "reed") && !node.child(key.data())) return;
                        }
                        if constexpr (std::is_same_v<std::remove_cvref_t<decltype(member)>, std::vector<DistributorCircuit>>) {
                            if (reading ? !node.child(key.data()) : member.empty()) return;
                        }
                        if constexpr (std::is_same_v<std::remove_cvref_t<decltype(member)>, PhysicalDrawing>) {
                            if (reading ? !node.child(key.data()) : member.inputs.empty()) return;
                        }
                        // Only a running assembly can derive its valves and governor from the solver.
                        if constexpr (std::is_same_v<T, EngineLayout<float>> || std::is_same_v<T, EngineLayout<double>>) {
                            const bool draft = reading ? node.attribute("incomplete").as_bool() : value.incomplete;
                            if (!draft && (key == "incomplete" || key == "valves" || key == "governor")) return;
                        }
                        field<reading>(node, key.data(), member);
                    }
                });
            }
        }
    }
}

static pugi::xml_document readXml(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input || input.tellg() > 8 * 1024 * 1024) throw std::runtime_error("Cannot read engine or file exceeds 8 MiB");
    input.seekg(0);
    pugi::xml_document xml;
    const auto parsed = xml.load(input);
    if (!parsed) throw std::invalid_argument(parsed.description());
    const auto root = xml.document_element();
    if (std::string_view(root.name()) != "engine" || std::string_view(root.attribute("version").value()) != "1"
        || root.next_sibling()) throw std::invalid_argument("Expected engine XML version 1");
    if (!root.child("assembly") && !root.child("measuredAssembly"))
        throw std::invalid_argument("Expected one engine assembly");
    return xml;
}

template<class T>
static BasicDocument<T> readAssembly(pugi::xml_node root) {
    if (!root.child("assembly")) throw std::invalid_argument("Measured assembly requires the drafting desk");
    // Older drawings used the red arc as the governor stop, or explicitly stored
    // the old V8 factory limit. Preserve custom limits, setpoints and warnings.
    auto assembly = root.child("assembly");
    auto ranges = assembly.child("ranges");
    const std::string_view model = assembly.attribute("model").value();
    // Old drawings stored one fixed inertia including the factory blades even after desk edits.
    // Split off that reference load once. New drawings store only the hub and shaft.
    auto prop = assembly.child("propeller");
    // The old sharp cone is now the slender, rounded-tip fairing.
    if (std::string_view(prop.attribute("spinner").value()) == "pointed")
        prop.attribute("spinner") = "tapered";
    if (prop && !prop.attribute("material")) {
        const bool wood = std::string_view(prop.attribute("bladeType").value()) == "wooden";
        prop.append_attribute("material") = wood ? "wood" : model == "v12" ? "composite" : "aluminium";
    }
    const auto legacyInertia = assembly.attribute("shaftInertia");
    const bool migrateInertia = legacyInertia && !assembly.attribute("hubShaftInertia");
    if (migrateInertia) {
        assembly.append_attribute("hubShaftInertia") = legacyInertia.value();
    }
    const auto legacyStops = assembly.child("propeller").child("pitchControl").attribute("fineStop_rad");
    auto limit = ranges.attribute("governorMaximum_rpm");
    if (ranges && (!limit || (model == "v8" && legacyStops && limit.as_float() == 2000))) {
        if (!limit) limit = ranges.append_attribute("governorMaximum_rpm");
        const bool aircraft = model == "v8" || model == "v12";
        limit = aircraft ? 5000.f : ranges.attribute("tachometerRedFrom_rpm").as_float();
        auto maximum = ranges.attribute("tachometerMaximum_rpm");
        if (aircraft && maximum.as_float() > 0 && maximum.as_float() < 5000) maximum = 5500;
    }
    BasicDocument<T> result{};
    field<true>(root, "assembly", result);
    if (result.physical.version != 1) throw std::invalid_argument("Unsupported physical drawing version");
    if (root.child("measuredAssembly")) {
        auto reference = std::make_shared<MeasuredAssembly>();
        field<true>(root,"measuredAssembly",*reference);
        reference->validate();
        result.reference = std::move(reference);
    }
    // Drawings saved by the workshop use single-precision fractions. Remove only
    // rounding error when reading them into a more precise solver; its physical
    // validation still rejects negative fractions and malformed compositions.
    if constexpr (std::is_same_v<T, double>) {
        for (auto& volume : result.volumes) {
            auto& c = volume.charge;
            const auto fractions = {&c.liquidFuelFraction, &c.vaporisedFuelFraction, &c.gasFuelFraction,
                                    &c.exhaustGasFraction, &c.oxygenFraction, &c.inertGasFraction};
            T total = 0;
            for (auto fraction : fractions) total += *fraction;
            if (std::abs(total - 1) <= std::numeric_limits<float>::epsilon())
                for (auto fraction : fractions) *fraction /= total;
        }
    }
    if (migrateInertia && result.hubShaftInertia > 0) {
        const float fraction = model == "v12" ? 3.f / 80.f : model == "v8" ? 2.25f / 8.f : .0046f / .006f;
        result.hubShaftInertia *= fraction;
    }
    return result;
}

// Optional evidence beside a legacy drawing. Saving the result embeds
// the observations so a copy remains self-contained when moved elsewhere.
template<class T>
static BasicDocument<T> withInputs(BasicDocument<T> d, const std::filesystem::path& path) {
    const auto companion = path.parent_path() / "inputs" / path.filename();
    if (!std::filesystem::exists(companion)) return d;
    std::ifstream input(companion,std::ios::binary | std::ios::ate);
    if (!input || input.tellg() > 1024*1024) throw std::invalid_argument("Invalid engine input file");
    input.seekg(0);
    pugi::xml_document xml;
    if (!xml.load(input)) throw std::invalid_argument("Invalid engine input XML");
    const auto root = xml.child("observations");
    if (root.attribute("assembly").value() != d.name || root.next_sibling())
        throw std::invalid_argument("Input observations belong to another assembly");
    PhysicalDrawing observations;
    field<true>(root,"physical",observations);
    if (observations.version != 1) throw std::invalid_argument("Unsupported observation version");
    for (const auto& entry : observations.inputs) {
        const auto found = std::ranges::find(d.physical.inputs,entry.id,&PhysicalInput::id);
        if (found == d.physical.inputs.end()) d.physical.inputs.push_back(entry);
        else if (found->origin == Origin::estimated &&
                 (entry.origin == Origin::measured || entry.origin == Origin::documented) &&
                 entry.source.find_first_not_of(" \t\r\n") != std::string::npos) *found = entry;
    }
    return d;
}

template<class T>
BasicDocument<T> load(const std::filesystem::path& path) {
    return withInputs(readAssembly<T>(readXml(path).document_element()),path);
}

Drawing loadDrawing(const std::filesystem::path& path, bool inspect) {
    auto xml = readXml(path);
    auto root = xml.document_element();
    if (root.child("assembly") && !inspect) return withInputs(readAssembly<float>(root),path);
    if (!root.child("measuredAssembly")) throw std::invalid_argument("No reference plates in this engine");
    MeasuredAssembly drawing{};
    field<true>(root, "measuredAssembly", drawing);
    drawing.validate();
    return drawing;
}

template BasicDocument<float> load<float>(const std::filesystem::path&);
template BasicDocument<double> load<double>(const std::filesystem::path&);

template<class D>
static void writeXml(const D& document, const char* type, const std::filesystem::path& path) {
    pugi::xml_document xml;
    auto root = xml.append_child("engine");
    root.append_attribute("version") = 1;
    field<false>(root, type, document);
    if constexpr (std::is_same_v<D,Document>)
        if (document.reference) field<false>(root,"measuredAssembly",*document.reference);
    // Finish writing beside the destination before replacing a previous design.
    auto temporary = path;
    temporary += ".writing";
    std::ofstream output(temporary, std::ios::binary | std::ios::noreplace);
    if (!output) throw std::runtime_error("Cannot create temporary engine file");
    try {
        output.exceptions(std::ios::badbit | std::ios::failbit);
        xml.save(output, "  ");
        output.close();
        std::filesystem::rename(temporary, path);
    } catch (...) {
        output.exceptions(std::ios::goodbit);
        output.close();
        std::error_code ignored;
        std::filesystem::remove(temporary, ignored);
        throw;
    }
}

void save(const Document& document, const std::filesystem::path& path) {
    writeXml(document, "assembly", path);
}
void save(const MeasuredAssembly& document, const std::filesystem::path& path) {
    document.validate();
    writeXml(document, "measuredAssembly", path);
}
}

} // namespace SimulatorSandbox
