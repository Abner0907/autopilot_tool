#include "param_metadata.h"

#include <QFile>
#include <QXmlStreamReader>

QHash<QString, ParamMetadata::Info>& ParamMetadata::infos()
{
  static QHash<QString, Info> parameterInfos;
  return parameterInfos;
}

bool& ParamMetadata::loaded()
{
  static bool isLoaded = false;
  return isLoaded;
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
  ensureLoaded();
  auto it = infos().constFind(paramName);
  return it == infos().constEnd() ? nullptr : &it.value();
}

QString ParamMetadata::shortDescription(const QString& paramName)
{
  const Info* meta = info(paramName);
  return meta ? meta->shortDesc : QString();
}
