#pragma once

#include <QJsonObject>
#include <QList>
#include <QString>
#include <optional>

/**
 * Structured, persistent log of manual annotation corrections made in the UI
 * (such as head/tail swaps triggered from FacingTimeline).
 *
 * Each entry records both the user-chosen bounds and the exact list of frames
 * whose stored centerline/tips were reversed so that a future Undo feature can
 * invert any entry losslessly.
 *
 * Persisted as plain indented JSON at `<runDir>/annotation_corrections.json`.
 */
namespace AnnotationCorrections {

enum class Action {
    HeadTailSwap
};

enum class AnchorMode {
    Prior,  // Marked from the start of the track up through anchorEndFrame
    After,  // Marked from anchorStartFrame through the end of the track
    Range   // Bounded on both ends: [anchorStartFrame, anchorEndFrame]
};

struct Entry {
    int id = 0;
    QString timestamp;
    Action action = Action::HeadTailSwap;
    int wormId = -1;
    int startFrame = -1;
    int endFrame = -1;
    AnchorMode anchorMode = AnchorMode::Range;
    std::optional<int> anchorStartFrame;
    std::optional<int> anchorEndFrame;
    QList<int> affectedFrames;
    bool undone = false;
};

struct Log {
    int schemaVersion = 1;
    QString videoPath;
    QList<Entry> entries;

    int nextId() const;
    Entry& append(Entry entry);
    void clear();
};

QString defaultFileName();
QString actionToString(Action action);
Action stringToAction(const QString& text, bool* ok = nullptr);
QString anchorModeToString(AnchorMode mode);
AnchorMode stringToAnchorMode(const QString& text, bool* ok = nullptr);

QJsonObject toJson(const Log& log);
bool fromJson(const QJsonObject& root, Log* outLog, QString* error = nullptr);
bool save(const QString& filePath, const Log& log, QString* error = nullptr);
bool load(const QString& filePath, Log* outLog, QString* error = nullptr);

} // namespace AnnotationCorrections
