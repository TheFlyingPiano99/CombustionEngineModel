#pragma once
#include "ui/workshop_ui.hpp"
#include "workshop/book.hpp"
#include <filesystem>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <stop_token>
#include <string>
#include <string_view>
#include <vector>

namespace SimulatorSandbox {

namespace scripture {

struct Edition { const char* code; const char* title; int rows; };
inline constexpr Edition editions[]{
    {"KJV","King James Version (1769)",31102},
    {"ASV","American Standard Version (1901)",31102},
    {"YLT","Young's Literal Translation (1898)",31102},
    {"HunKar","Revide\xc3\xa1lt K\xc3\xa1roli Biblia (1908)",31170}
};
using Fetch=std::function<bool(const std::string&,std::string&,std::stop_token)>;

struct Passage {
    int first,last;
    bool contains(int i) const { return i>=first && i<=last; }
};
struct Bookmark {
    std::string code,first,last;
    bool operator==(const Bookmark&) const=default;
};
struct Library {
    int edition=0;
    std::vector<Bookmark> bookmarks;
    static Library read(const std::filesystem::path& directory);
    bool write(const std::filesystem::path& directory) const;
};

struct Verse {
    std::string reference,number,text,normalized;
    int firstLine;
};
struct Line {
    int verse,offset,count; // UTF-8 byte range, not codepoint indices
};
struct Print {
    int width=0,height=0;
    std::vector<Color> pixels;
};

class Volume {
public:
    static constexpr int width=784,height=1008,rows=23,linesPerSpread=4*rows;
    std::vector<Verse> verses;
    std::vector<Line> lines;
    int spreads() const { return (int(lines.size())+linesPerSpread-1)/linesPerSpread; }
    int spreadOf(int i) const { return verses[i].firstLine/linesPerSpread; }
    static std::unique_ptr<Volume> load(int edition,const std::filesystem::path& directory,
                                        const Fetch& fetch,std::stop_token stop);
    std::vector<int> search(const std::string& query) const;
    std::optional<Passage> resolve(const Bookmark& mark) const;
    Bookmark bookmark(Passage range) const;
    std::optional<int> pick(int spread,float u,float v) const;
    void print(Print& atlas,int spread,int row,std::optional<Passage> selected,
               const std::vector<Passage>& marks) const;
    static Print cover();
private:
    struct Type;
    std::shared_ptr<Type> type;
    int edition=0;
    bool parse(std::string_view csv,std::stop_token stop);
    void paginate(std::stop_token stop);
};

class Bible {
public:
    Bible()=default;
    explicit Bible(std::filesystem::path root):directory(std::move(root)){}
    ~Bible() { cancel.request_stop(); }
    workshop::Book book;
    Fetch fetch;
    void open();
    void advance(float seconds);
    void controls(workshop_ui::Input& input,Vector2 mouse,float w,float h);
    void draw(float w,float h,Vector2 mouse) const;
    // Atlas is uploaded only on a new sheet or highlight change.
    const Print* updatePrint();
    bool readable() const { return bool(volume); }
    int restingRow() const { return bottom==book.spread ? 1 : 0; }
    static float scale(float w,float h);
private:
    enum class Panel { none, editions, results, bookmarks };
    Panel panel=Panel::none;
    std::filesystem::path directory;
    Library library;
    std::unique_ptr<Volume> volume;
    std::stop_source cancel;
    std::future<std::unique_ptr<Volume>> pending;
    int requested=-1;
    bool loading=false,initialized=false,saveError=false;
    std::optional<Bookmark> jump;
    std::string query;
    bool typing=false,drag=false;
    int scroll=0,anchor=-1;
    std::vector<int> hits;
    std::vector<Passage> marks;
    std::optional<Passage> selection;
    Print atlas;
    int top=-1,bottom=-1;
    void load(int edition);
    void save();
    void restoreMarks();
    void select(Passage range,bool go);
    void find();
    void panelAction(int row,bool erase);
    int entries() const;
};
} // namespace scripture

} // namespace SimulatorSandbox
