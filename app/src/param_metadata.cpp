#include "param_metadata.h"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonParseError>
#include <QXmlStreamReader>

QHash<QString, ParamMetadata::Info>& ParamMetadata::infos()
{
  static QHash<QString, Info> parameterInfos;
  return parameterInfos;
}

QHash<QString, ParamMetadata::Info>& ParamMetadata::vehicleInfos()
{
  static QHash<QString, Info> vehicleParameterInfos;
  return vehicleParameterInfos;
}

bool& ParamMetadata::loaded()
{
  static bool isLoaded = false;
  return isLoaded;
}

QStringList ParamMetadata::namesStartingWith(const QString& prefix)
{
  ensureLoaded();
  QStringList names;
  for (const auto* source : { &infos(), &vehicleInfos() })
  {
    for (auto it = source->cbegin(); it != source->cend(); ++it)
    {
      if (it.key().startsWith(prefix))
      {
        names.append(it.key());
      }
    }
  }
  names.removeDuplicates();
  names.sort();
  return names;
}

void ParamMetadata::ensureLoaded()
{
  if (loaded())
  {
    return;
  }
  loaded() = true;  // even on failure, don't retry every call

  QFile file(":/parameters.xml");
  if (!file.open(QIODevice::ReadOnly))
  {
    return;
  }

  QXmlStreamReader xml(&file);
  Info current;
  bool inParameter = false;

  while (!xml.atEnd() && !xml.hasError())
  {
    const QXmlStreamReader::TokenType token = xml.readNext();

    if (token == QXmlStreamReader::StartElement)
    {
      const QStringView name = xml.name();

      if (name == QLatin1String("parameter"))
      {
        current = Info();
        current.name = xml.attributes().value("name").toString();
        inParameter = !current.name.isEmpty();

        if (xml.attributes().hasAttribute("default"))
        {
          current.defaultText = xml.attributes().value("default").toString();
          current.defaultValue = current.defaultText.toDouble(&current.hasDefault);
        }
        continue;
      }

      if (!inParameter)
      {
        continue;
      }

      if (name == QLatin1String("short_desc"))
      {
        current.shortDesc = xml.readElementText().trimmed().simplified();
      }
      else if (name == QLatin1String("long_desc"))
      {
        current.longDesc = xml.readElementText().trimmed().simplified();
      }
      else if (name == QLatin1String("unit"))
      {
        current.units = xml.readElementText().trimmed();
      }
      else if (name == QLatin1String("min"))
      {
        current.min = xml.readElementText().trimmed().toDouble(&current.hasMin);
      }
      else if (name == QLatin1String("max"))
      {
        current.max = xml.readElementText().trimmed().toDouble(&current.hasMax);
      }
      else if (name == QLatin1String("decimal"))
      {
        bool ok = false;
        const int decimals = xml.readElementText().trimmed().toInt(&ok);
        current.decimals = ok ? decimals : -1;
      }
      else if (name == QLatin1String("reboot_required"))
      {
        current.rebootRequired = xml.readElementText().trimmed().compare("true", Qt::CaseInsensitive) == 0;
      }
      else if (name == QLatin1String("value"))
      {
        EnumValue entry;
        bool ok = false;
        entry.code = xml.attributes().value("code").toString().toDouble(&ok);
        entry.label = xml.readElementText().trimmed();
        if (ok)
        {
          current.enumValues.append(entry);
        }
      }
      else if (name == QLatin1String("bit"))
      {
        BitmaskBit bit;
        bool ok = false;
        bit.index = xml.attributes().value("index").toString().toInt(&ok);
        bit.label = xml.readElementText().trimmed();
        if (ok)
        {
          current.bitmaskBits.append(bit);
        }
      }
    }
    else if (token == QXmlStreamReader::EndElement && xml.name() == QLatin1String("parameter"))
    {
      if (inParameter)
      {
        infos().insert(current.name, current);
      }
      inParameter = false;
      current = Info();
    }
  }
}

const ParamMetadata::Info* ParamMetadata::info(const QString& paramName)
{
  // The vehicle's own metadata first: it describes the firmware that is
  // actually running, down to the parameters a vendor added, which the
  // bundled copy of one PX4 version cannot know about.
  const auto vehicle = vehicleInfos().constFind(paramName);
  if (vehicle != vehicleInfos().constEnd())
  {
    return &vehicle.value();
  }

  ensureLoaded();
  auto it = infos().constFind(paramName);
  return it == infos().constEnd() ? nullptr : &it.value();
}

QString ParamMetadata::shortDescription(const QString& paramName)
{
  const Info* meta = info(paramName);
  return meta ? meta->shortDesc : QString();
}

namespace
{
// One <parameter> as px4params/jsonout.py writes it. Anything absent is
// simply not set - the fields are optional in the schema, and a parameter
// with nothing but a name is still worth having (its name is then all the
// viewer shows, exactly as with an unknown one).
ParamMetadata::Info infoFromJson(const QJsonObject& obj)
{
  ParamMetadata::Info info;
  info.name = obj["name"].toString();
  info.shortDesc = obj["shortDesc"].toString().simplified();
  info.longDesc = obj["longDesc"].toString().simplified();
  info.units = obj["units"].toString().trimmed();

  // "default", "min" and "max" are written as JSON numbers of the
  // parameter's own type (an int for Int32, a double for Float), so they
  // are read as numbers rather than parsed out of strings. A string is
  // still accepted: hand-written metadata does turn up.
  const auto number = [](const QJsonValue& value, bool* present) {
    if (value.isDouble())
    {
      *present = true;
      return value.toDouble();
    }
    if (value.isString())
    {
      return value.toString().toDouble(present);
    }
    *present = false;
    return 0.0;
  };

  info.defaultValue = number(obj["default"], &info.hasDefault);
  if (info.hasDefault)
  {
    // What the editor shows in "default: ..." - the JSON number as
    // written, without the trailing zeros a plain double conversion adds.
    info.defaultText = QString::number(info.defaultValue, 'g', 9);
  }
  info.min = number(obj["min"], &info.hasMin);
  info.max = number(obj["max"], &info.hasMax);

  if (obj.contains("decimalPlaces"))
  {
    info.decimals = obj["decimalPlaces"].toInt(-1);
  }
  info.rebootRequired = obj["rebootRequired"].toBool();

  for (const QJsonValue& entry : obj["values"].toArray())
  {
    const QJsonObject value = entry.toObject();
    if (!value.contains("value"))
    {
      continue;
    }
    ParamMetadata::EnumValue enumValue;
    enumValue.code = value["value"].toDouble();
    enumValue.label = value["description"].toString().trimmed();
    info.enumValues.append(enumValue);
  }

  for (const QJsonValue& entry : obj["bitmask"].toArray())
  {
    const QJsonObject bit = entry.toObject();
    if (!bit.contains("index"))
    {
      continue;
    }
    ParamMetadata::BitmaskBit bitmaskBit;
    bitmaskBit.index = bit["index"].toInt();
    bitmaskBit.label = bit["description"].toString().trimmed();
    info.bitmaskBits.append(bitmaskBit);
  }

  return info;
}
}  // namespace

bool ParamMetadata::setVehicleMetadata(const QByteArray& json, QString* error, int* version)
{
  const auto fail = [error](const QString& message) {
    if (error)
    {
      *error = message;
    }
    return false;
  };
  if (error)
  {
    error->clear();
  }

  QJsonParseError parseError{};
  const QJsonDocument doc = QJsonDocument::fromJson(json, &parseError);
  if (parseError.error != QJsonParseError::NoError)
  {
    return fail(QString("not valid JSON: %1 (at byte %2)").arg(parseError.errorString()).arg(parseError.offset));
  }
  if (!doc.isObject())
  {
    return fail("not a parameter metadata document");
  }

  const QJsonObject root = doc.object();
  const QJsonArray parameters = root["parameters"].toArray();
  if (parameters.isEmpty())
  {
    return fail("the file describes no parameters");
  }

  // Built to one side and swapped in, so a file that turns out to be
  // unreadable half way through does not leave the viewer describing
  // parameters from two different sources.
  QHash<QString, Info> parsed;
  parsed.reserve(parameters.size());
  for (const QJsonValue& entry : parameters)
  {
    Info info = infoFromJson(entry.toObject());
    if (!info.name.isEmpty())
    {
      parsed.insert(info.name, info);
    }
  }
  if (parsed.isEmpty())
  {
    return fail("the file describes no named parameters");
  }

  vehicleInfos() = std::move(parsed);
  if (version)
  {
    *version = root["version"].toInt();
  }
  return true;
}

const ParamMetadata::Info* ParamMetadata::vehicleInfo(const QString& paramName)
{
  const auto it = vehicleInfos().constFind(paramName);
  return it == vehicleInfos().constEnd() ? nullptr : &it.value();
}

void ParamMetadata::clearVehicleMetadata()
{
  vehicleInfos().clear();
}

bool ParamMetadata::hasVehicleMetadata()
{
  return !vehicleInfos().isEmpty();
}

int ParamMetadata::vehicleParameterCount()
{
  return vehicleInfos().size();
}
