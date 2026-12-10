#include "annotationcorrectionlog.h"

#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonParseError>
#include <QSaveFile>

namespace AnnotationCorrections {

int Log::nextId() const
{
    int maxId = 0;
    for (const Entry& e : entries) {
        if (e.id > maxId) maxId = e.id;
    }
    return maxId + 1;
}

Entry& Log::append(Entry entry)
{
    if (entry.id <= 0) {
        entry.id = nextId();
    }
    if (entry.timestamp.isEmpty()) {
        entry.timestamp = QDateTime::currentDateTime().toString(Qt::ISODate);
    }
    entries.append(std::move(entry));
    return entries.last();
}

void Log::clear()
{
    videoPath.clear();
    entries.clear();
}

QString defaultFileName()
{
    return QStringLiteral("annotation_corrections.json");
}

QString actionToString(Action action)
{
    switch (action) {
    case Action::HeadTailSwap:
        return QStringLiteral("head_tail_swap");
    }
    return QStringLiteral("head_tail_swap");
}

Action stringToAction(const QString& text, bool* ok)
{
    if (text == QLatin1String("head_tail_swap")) {
        if (ok) *ok = true;
        return Action::HeadTailSwap;
    }
    if (ok) *ok = false;
    return Action::HeadTailSwap;
}

QString anchorModeToString(AnchorMode mode)
{
    switch (mode) {
    case AnchorMode::Prior: return QStringLiteral("prior");
    case AnchorMode::After: return QStringLiteral("after");
    case AnchorMode::Range: return QStringLiteral("range");
    }
    return QStringLiteral("range");
}

AnchorMode stringToAnchorMode(const QString& text, bool* ok)
{
    if (text == QLatin1String("prior")) {
        if (ok) *ok = true;
        return AnchorMode::Prior;
    }
    if (text == QLatin1String("after")) {
        if (ok) *ok = true;
        return AnchorMode::After;
    }
    if (text == QLatin1String("range")) {
        if (ok) *ok = true;
        return AnchorMode::Range;
    }
    if (ok) *ok = false;
    return AnchorMode::Range;
}

QJsonObject toJson(const Log& log)
{
    QJsonObject root;
    root.insert(QStringLiteral("format"), QStringLiteral("yawt_annotation_corrections"));
    root.insert(QStringLiteral("schemaVersion"), log.schemaVersion);
    if (!log.videoPath.isEmpty()) {
        root.insert(QStringLiteral("videoPath"), log.videoPath);
    }

    QJsonArray arr;
    for (const Entry& e : log.entries) {
        QJsonObject obj;
        obj.insert(QStringLiteral("id"), e.id);
        obj.insert(QStringLiteral("timestamp"), e.timestamp);
        obj.insert(QStringLiteral("action"), actionToString(e.action));
        obj.insert(QStringLiteral("wormId"), e.wormId);
        obj.insert(QStringLiteral("startFrame"), e.startFrame);
        obj.insert(QStringLiteral("endFrame"), e.endFrame);
        obj.insert(QStringLiteral("anchorMode"), anchorModeToString(e.anchorMode));
        if (e.anchorStartFrame.has_value()) {
            obj.insert(QStringLiteral("anchorStartFrame"), *e.anchorStartFrame);
        }
        if (e.anchorEndFrame.has_value()) {
            obj.insert(QStringLiteral("anchorEndFrame"), *e.anchorEndFrame);
        }
        obj.insert(QStringLiteral("affectedFrameCount"), e.affectedFrames.size());
        QJsonArray framesArr;
        for (int f : e.affectedFrames) {
            framesArr.append(f);
        }
        obj.insert(QStringLiteral("affectedFrames"), framesArr);
        obj.insert(QStringLiteral("undone"), e.undone);
        arr.append(obj);
    }
    root.insert(QStringLiteral("entries"), arr);
    return root;
}

bool fromJson(const QJsonObject& root, Log* outLog, QString* error)
{
    if (!outLog) return false;
    if (root.value(QStringLiteral("format")).toString() != QLatin1String("yawt_annotation_corrections")) {
        if (error) *error = QStringLiteral("Unsupported annotation corrections format.");
        return false;
    }
    const int schemaVersion = root.value(QStringLiteral("schemaVersion")).toInt(-1);
    if (schemaVersion != 1) {
        if (error) *error = QStringLiteral("Unsupported annotation corrections schema version.");
        return false;
    }

    Log parsed;
    parsed.schemaVersion = schemaVersion;
    parsed.videoPath = root.value(QStringLiteral("videoPath")).toString();

    const QJsonValue entriesVal = root.value(QStringLiteral("entries"));
    if (!entriesVal.isArray()) {
        if (error) *error = QStringLiteral("Missing entries array in annotation corrections log.");
        return false;
    }

    const QJsonArray arr = entriesVal.toArray();
    for (const QJsonValue& v : arr) {
        if (!v.isObject()) continue;
        const QJsonObject obj = v.toObject();
        bool actionOk = false;
        const Action action = stringToAction(obj.value(QStringLiteral("action")).toString(), &actionOk);
        if (!actionOk) continue;

        bool modeOk = false;
        const AnchorMode mode = stringToAnchorMode(obj.value(QStringLiteral("anchorMode")).toString(), &modeOk);

        Entry e;
        e.id = obj.value(QStringLiteral("id")).toInt(0);
        e.timestamp = obj.value(QStringLiteral("timestamp")).toString();
        e.action = action;
        e.wormId = obj.value(QStringLiteral("wormId")).toInt(-1);
        e.startFrame = obj.value(QStringLiteral("startFrame")).toInt(-1);
        e.endFrame = obj.value(QStringLiteral("endFrame")).toInt(-1);
        e.anchorMode = modeOk ? mode : AnchorMode::Range;
        if (obj.contains(QStringLiteral("anchorStartFrame")) && !obj.value(QStringLiteral("anchorStartFrame")).isNull()) {
            e.anchorStartFrame = obj.value(QStringLiteral("anchorStartFrame")).toInt();
        }
        if (obj.contains(QStringLiteral("anchorEndFrame")) && !obj.value(QStringLiteral("anchorEndFrame")).isNull()) {
            e.anchorEndFrame = obj.value(QStringLiteral("anchorEndFrame")).toInt();
        }
        const QJsonArray framesArr = obj.value(QStringLiteral("affectedFrames")).toArray();
        e.affectedFrames.reserve(framesArr.size());
        for (const QJsonValue& fv : framesArr) {
            if (fv.isDouble()) {
                e.affectedFrames.append(fv.toInt());
            }
        }
        e.undone = obj.value(QStringLiteral("undone")).toBool(false);
        parsed.entries.append(std::move(e));
    }

    *outLog = std::move(parsed);
    return true;
}

bool save(const QString& filePath, const Log& log, QString* error)
{
    const QFileInfo info(filePath);
    QDir dir = info.absoluteDir();
    if (!dir.exists() && !dir.mkpath(QStringLiteral("."))) {
        if (error) *error = QStringLiteral("Could not create directory %1").arg(dir.absolutePath());
        return false;
    }

    QSaveFile file(filePath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        if (error) *error = file.errorString();
        return false;
    }
    const QByteArray bytes = QJsonDocument(toJson(log)).toJson(QJsonDocument::Indented);
    if (file.write(bytes) != bytes.size()) {
        if (error) *error = file.errorString();
        file.cancelWriting();
        return false;
    }
    if (!file.commit()) {
        if (error) *error = file.errorString();
        return false;
    }
    return true;
}

bool load(const QString& filePath, Log* outLog, QString* error)
{
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly)) {
        if (error) *error = file.errorString();
        return false;
    }
    QJsonParseError parseError;
    const QJsonDocument doc = QJsonDocument::fromJson(file.readAll(), &parseError);
    if (parseError.error != QJsonParseError::NoError || !doc.isObject()) {
        if (error) {
            *error = parseError.error != QJsonParseError::NoError
                         ? parseError.errorString()
                         : QStringLiteral("Annotation corrections JSON root is not an object.");
        }
        return false;
    }
    return fromJson(doc.object(), outLog, error);
}

} // namespace AnnotationCorrections
