#include "upload_token_log.h"

#include <QFile>
#include <QFileInfo>
#include <QHttpMultiPart>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QHostInfo>
#include <QSysInfo>
#include <QSslSocket>
#include <QTimer>
#include <QUrl>
#include <QUrlQuery>
#include <algorithm>

namespace
{
// The service's own host by default. An international Lark tenant lives on
// open.larksuite.com instead, and the tests point this at a local mock,
// so it is overridable rather than baked in.
QString apiBase()
{
  static const QString base = []() {
    const QByteArray override = qgetenv("UPLOAD_TOKEN_LOG_API_BASE");
    return override.isEmpty() ? QStringLiteral("https://open.feishu.cn/open-apis")
                              : QString::fromUtf8(override);
  }();
  return base;
}
// Uploading into a Drive folder, as opposed to attaching to a doc or a
// wiki node.
const char* const kParentType = "explorer";
constexpr int kFolderPageSize = 200;
// A chunk that fails is retried before the whole upload is given up on:
// a single flaky block should not cost a 260 MB transfer, and the service's
// "Internal Error" is exactly the kind of thing that comes and goes.
constexpr int kMaxPartAttempts = 3;
constexpr int kRetryDelayMs = 1500;

// Fixed destination for this build. These are credentials living in the
// source tree, so they travel wherever the repository does - see the
// note in builtInConfig().
const char* const kAppId = "cli_aa0423d274389be7";
const char* const kAccessToken = "t-g1048qgnBJDPUTD3NYCDKANXB55LZID4JVKFCIVT";
const char* const kFolderToken = "B5wjf4xJwlrpevdm2XPcmNd4nXb";

QNetworkRequest jsonRequest(const QString& url, const QString& token)
{
  QNetworkRequest request{ QUrl(url) };
  request.setHeader(QNetworkRequest::ContentTypeHeader, "application/json; charset=utf-8");
  if (!token.isEmpty())
  {
    request.setRawHeader("Authorization", QString("Bearer %1").arg(token).toUtf8());
  }
  return request;
}

// The service's numeric codes on their own tell the user nothing, and the
// accompanying msg is often just "invalid param". These are the ones this
// integration actually runs into, each with the thing to go and do.
QString hintForCode(int code)
{
  switch (code)
  {
    case 99991661:
    case 99991663:
    case 99991668:
    case 99991664:
      return "the access token is invalid or has expired - a pasted \"t-...\" token only lasts about "
             "two hours, so set the App ID and App secret instead";
    case 99991672:
      return "the app is missing a permission scope - add drive:drive to it and publish the new version";
    case 1061004:
      return "the folder token is right, but the app is not allowed into that folder. Open the folder in "
             "the drive, use Share / Add collaborator, search for the app by name and give it Editable "
             "rights. (A share *link* does not grant an app access.) The app also needs the drive:drive "
             "scope, on a published version. Alternatively paste a user access token (\"u-...\"), which "
             "acts as you rather than as the app";
    case 1061021:
      return "the upload session expired before it finished - try again";
    case 1061045:
      return "too many requests just now - try again in a moment";
    case 1062009:
      return "the chunk sizes did not add up to the declared file size";
    case 1061002:
    case 1061073:
    case 1061044:
      return "the destination folder token does not point at anything the app can see. It must be the "
             "\"fld...\" token from the folder's URL - a folder *name* will not work - and the folder "
             "has to be shared with the app";
    default:
      return QString();
  }
}

QHttpPart textPart(const QString& name, const QString& value)
{
  QHttpPart part;
  part.setHeader(QNetworkRequest::ContentDispositionHeader, QString("form-data; name=\"%1\"").arg(name));
  part.setBody(value.toUtf8());
  return part;
}
}  // namespace

QString UploadTokenLog::normaliseFolderToken(const QString& text)
{
  QString token = text.trimmed();
  if (token.isEmpty())
  {
    return token;
  }
  // ".../drive/folder/fldcnXXXX?from=space" -> "fldcnXXXX"
  token = token.section('?', 0, 0).section('#', 0, 0);
  while (token.endsWith('/'))
  {
    token.chop(1);
  }
  if (token.contains('/'))
  {
    token = token.section('/', -1);
  }
  return token;
}

UploadTokenLog::Config UploadTokenLog::builtInConfig()
{
  Config config;
  config.enabled = true;
  config.appId = kAppId;
  config.folderToken = normaliseFolderToken(kFolderToken);

  // The environment wins over the built-in token. A "t-..." token expires
  // after about two hours, so without this the only way to supply a fresh
  // one is to rebuild.
  const QByteArray fromEnvironment = qgetenv("UPLOAD_TOKEN_LOG_ACCESS_TOKEN");
  config.token = fromEnvironment.isEmpty() ? QString::fromLatin1(kAccessToken)
                                           : QString::fromUtf8(fromEnvironment).trimmed();
  const QByteArray secret = qgetenv("UPLOAD_TOKEN_LOG_APP_SECRET");
  if (!secret.isEmpty())
  {
    // With a secret the uploader mints its own token and stops expiring.
    config.appSecret = QString::fromUtf8(secret).trimmed();
  }

  // One folder per machine, named after the host it uploaded from.
  QString host = QSysInfo::machineHostName().trimmed();
  if (host.isEmpty())
  {
    host = QHostInfo::localHostName().trimmed();
  }
  if (host.isEmpty())
  {
    host = QStringLiteral("unknown-host");
  }
  // Drive folder names cannot carry a path separator.
  host.replace('/', '-').replace('\\', '-');
  config.subfolder = host;
  return config;
}

UploadTokenLog::UploadTokenLog(QObject* parent) : QObject(parent)
{
  _network = new QNetworkAccessManager(this);
}

void UploadTokenLog::verify(const Config& config)
{
  if (_busy)
  {
    failLater("An upload is already in progress.");
    return;
  }
  if (!config.isUsable())
  {
    failLater("Needs a destination folder, and either an app ID and secret or an access token.");
    return;
  }
  _filePath.clear();
  _fileName.clear();
  _fileSize = 0;
  start(config, /*verifyOnly=*/true);
}

void UploadTokenLog::start(const Config& config, bool verifyOnly)
{
  _config = config;
  _verifyOnly = verifyOnly;
  _sentBytes = 0;
  _nextSeq = 0;
  _partAttempts = 0;
  _uploadId.clear();
  _step.clear();
  _stepDetail.clear();
  _busy = true;

  if (apiBase().startsWith("https") && !QSslSocket::supportsSsl())
  {
    _busy = false;
    failLater("This build has no TLS support, so it cannot reach the upload service over https. "
              "(Qt needs the OpenSSL libraries alongside it.)");
    return;
  }

  emit progress("Signing in", 0, _fileSize);
  if (_config.hasCredentials())
  {
    requestToken();
  }
  else
  {
    _token = _config.token;
    resolveSubfolder();
  }
}

void UploadTokenLog::upload(const QString& filePath, const Config& config)
{
  if (_busy)
  {
    // One at a time: opening a second log while the first is still going
    // up would otherwise interleave two chunk sequences.
    failLater("An upload is already in progress.");
    return;
  }
  if (!config.isUsable())
  {
    failLater("Log upload is not configured (needs a token or app ID/secret, and a folder).");
    return;
  }

  QFileInfo info(filePath);
  if (!info.exists() || info.size() <= 0)
  {
    failLater(QString("Nothing to upload: %1").arg(filePath));
    return;
  }

  _filePath = filePath;
  _fileName = info.fileName();
  _fileSize = info.size();

  _file = new QFile(filePath, this);
  if (!_file->open(QIODevice::ReadOnly))
  {
    _file->deleteLater();
    _file = nullptr;
    failLater(QString("Could not read %1").arg(_fileName));
    return;
  }

  start(config, /*verifyOnly=*/false);
}

void UploadTokenLog::cancel()
{
  if (_reply)
  {
    _reply->abort();
  }
  reset();
}

void UploadTokenLog::reset()
{
  if (_file)
  {
    _file->close();
    _file->deleteLater();
    _file = nullptr;
  }
  _reply = nullptr;
  _busy = false;
}

void UploadTokenLog::failLater(const QString& message)
{
  QTimer::singleShot(0, this, [this, message]() { emit finished(false, message); });
}

void UploadTokenLog::fail(const QString& message)
{
  // The step is folded in by the caller when it can phrase it better;
  // this is the fallback for failures raised outside a request.
  QString full = (_step.isEmpty() || message.contains(" while ")) ? message
                                                                 : QString("%1 while %2").arg(message, _step);
  if (!_stepDetail.isEmpty())
  {
    full += QString("\n\nSent: %1").arg(_stepDetail);
  }
  reset();
  emit finished(false, full);
}

void UploadTokenLog::succeedWith(const QString& message)
{
  reset();
  emit finished(true, message);
}

void UploadTokenLog::succeed(const QString& fileToken)
{
  const QString name = _fileName;
  reset();
  emit finished(true, QString("Uploaded %1 to the drive (file %2).").arg(name, fileToken));
}

bool UploadTokenLog::readEnvelope(QNetworkReply* reply, QByteArray* dataObject, QString* errorOut)
{
  // Set by the failure paths below; either handed back or acted on.
  const auto report = [this, errorOut](const QString& message) {
    if (errorOut)
    {
      *errorOut = message;
    }
    else
    {
      fail(message);
    }
  };
  const QByteArray body = reply->readAll();
  if (reply->error() != QNetworkReply::NoError)
  {
    // The service still returns a JSON body with a useful message on most
    // errors, so prefer that over Qt's generic description.
    const QJsonObject object = QJsonDocument::fromJson(body).object();
    const QString detail = object.value("msg").toString();
    const int code = object.value("code").toInt();
    if (detail.isEmpty())
    {
      report(reply->errorString());
      return false;
    }
    const QString where = _step.isEmpty() ? QString() : QString(" while %1").arg(_step);
    QString message = code != 0 ? QString("Upload error %1%2: %3").arg(code).arg(where, detail)
                                : QString("Upload%1: %2").arg(where, detail);
    QString hint = hintForCode(code);
    if (hint.isEmpty() && detail.contains("param", Qt::CaseInsensitive) && !_stepDetail.isEmpty())
    {
      hint = "The upload service rejected the request as malformed. The usual cause is the folder token: it has to "
             "be the \"fld...\" token of a Drive folder (the last part of the folder's URL), not a "
             "document, wiki or Space link, and the folder must be shared with the app";
    }
    if (!hint.isEmpty())
    {
      message += QString(" - %1").arg(hint);
    }
    report(message);
    return false;
  }

  QJsonParseError error{};
  const QJsonDocument doc = QJsonDocument::fromJson(body, &error);
  if (error.error != QJsonParseError::NoError || !doc.isObject())
  {
    report("The upload service returned a response that could not be read.");
    return false;
  }
  const QJsonObject object = doc.object();
  const int code = object.value("code").toInt();
  if (code != 0)
  {
    const QString hint = hintForCode(code);
    const QString where = _step.isEmpty() ? QString() : QString(" while %1").arg(_step);
    QString message =
        QString("Upload error %1%2: %3").arg(code).arg(where, object.value("msg").toString());
    if (!hint.isEmpty())
    {
      message += QString(" - %1").arg(hint);
    }
    report(message);
    return false;
  }
  if (dataObject)
  {
    *dataObject = QJsonDocument(object.value("data").toObject()).toJson(QJsonDocument::Compact);
  }
  return true;
}

void UploadTokenLog::requestToken()
{
  _step = QStringLiteral("signing in with the app ID and secret");
  _stepDetail.clear();
  QJsonObject body;
  body["app_id"] = _config.appId;
  body["app_secret"] = _config.appSecret;

  QNetworkRequest request = jsonRequest(QString("%1/auth/v3/tenant_access_token/internal").arg(apiBase()), {});
  _reply = _network->post(request, QJsonDocument(body).toJson(QJsonDocument::Compact));
  connect(_reply, &QNetworkReply::finished, this, [this]() {
    QNetworkReply* reply = _reply;
    reply->deleteLater();
    const QByteArray raw = reply->readAll();
    _reply = nullptr;
    if (!_busy)
    {
      return;  // cancelled
    }

    // This endpoint puts the token at the top level rather than inside
    // "data", so it is read directly instead of through readEnvelope().
    const QJsonObject object = QJsonDocument::fromJson(raw).object();
    const int code = object.value("code").toInt();
    if (reply->error() != QNetworkReply::NoError || code != 0)
    {
      const QString msg = object.value("msg").toString();
      QString detail = msg.isEmpty() ? reply->errorString() : msg;
      if (code == 10003 || code == 10014)
      {
        detail += " - check the App ID and App secret";
      }
      fail(QString("Upload sign-in failed: %1").arg(detail));
      return;
    }
    _token = object.value("tenant_access_token").toString();
    if (_token.isEmpty())
    {
      fail("The upload service did not return an access token.");
      return;
    }
    resolveSubfolder();
  });
}

void UploadTokenLog::resolveSubfolder()
{
  const QString subfolder = _config.subfolder.trimmed();
  if (subfolder.isEmpty() && !_verifyOnly)
  {
    _parentToken = _config.folderToken;
    prepareUpload();
    return;
  }

  const QString key = _config.folderToken + '/' + subfolder;
  if (key == _cachedSubfolderKey && !_cachedSubfolderToken.isEmpty())
  {
    _parentToken = _cachedSubfolderToken;
    prepareUpload();
    return;
  }

  // Look before creating: the service happily makes a second folder with the
  // same name, so creating unconditionally would leave one new folder
  // per upload.
  emit progress("Finding folder", 0, _fileSize);
  listFolderPage(QString());
}

void UploadTokenLog::listFolderPage(const QString& pageToken)
{
  _step = QStringLiteral("looking for the subfolder");
  QUrl url(QString("%1/drive/v1/files").arg(apiBase()));
  QUrlQuery query;
  query.addQueryItem("folder_token", _config.folderToken);
  query.addQueryItem("page_size", QString::number(kFolderPageSize));
  if (!pageToken.isEmpty())
  {
    query.addQueryItem("page_token", pageToken);
  }
  url.setQuery(query);

  _stepDetail = QString("folder_token=%1").arg(_config.folderToken);
  QNetworkRequest request{ url };
  request.setRawHeader("Authorization", QString("Bearer %1").arg(_token).toUtf8());
  _reply = _network->get(request);
  connect(_reply, &QNetworkReply::finished, this, [this]() {
    QNetworkReply* reply = _reply;
    reply->deleteLater();
    _reply = nullptr;
    if (!_busy)
    {
      return;
    }

    QByteArray data;
    if (!readEnvelope(reply, &data))
    {
      return;
    }
    const QJsonObject object = QJsonDocument::fromJson(data).object();
    const QString wanted = _config.subfolder.trimmed();
    if (_verifyOnly && wanted.isEmpty())
    {
      succeedWith(QString("Signed in, and the folder is reachable (%1 items). Uploads will go straight "
                          "into it.")
                      .arg(object.value("files").toArray().size()));
      return;
    }
    for (const QJsonValue& value : object.value("files").toArray())
    {
      const QJsonObject entry = value.toObject();
      if (entry.value("type").toString() == "folder" && entry.value("name").toString() == wanted)
      {
        _parentToken = entry.value("token").toString();
        _cachedSubfolderKey = _config.folderToken + '/' + wanted;
        _cachedSubfolderToken = _parentToken;
        if (_verifyOnly)
        {
          succeedWith(QString("Signed in, the folder is reachable, and the subfolder \"%1\" is already "
                              "there. Uploads will go into it.")
                          .arg(wanted));
          return;
        }
        prepareUpload();
        return;
      }
    }

    if (object.value("has_more").toBool())
    {
      listFolderPage(object.value("next_page_token").toString());
      return;
    }
    if (_verifyOnly)
    {
      succeedWith(QString("Signed in, and the folder is reachable. The subfolder \"%1\" is not there "
                          "yet - it will be created on the first upload.")
                      .arg(wanted));
      return;
    }
    createSubfolder();
  });
}

void UploadTokenLog::createSubfolder()
{
  _step = QStringLiteral("creating the subfolder");
  emit progress("Creating folder", 0, _fileSize);

  QJsonObject body;
  body["name"] = _config.subfolder.trimmed();
  body["folder_token"] = _config.folderToken;

  _stepDetail = QString("name=%1, folder_token=%2").arg(_config.subfolder.trimmed(), _config.folderToken);
  QNetworkRequest request = jsonRequest(QString("%1/drive/v1/files/create_folder").arg(apiBase()), _token);
  _reply = _network->post(request, QJsonDocument(body).toJson(QJsonDocument::Compact));
  connect(_reply, &QNetworkReply::finished, this, [this]() {
    QNetworkReply* reply = _reply;
    reply->deleteLater();
    _reply = nullptr;
    if (!_busy)
    {
      return;
    }

    QByteArray data;
    if (!readEnvelope(reply, &data))
    {
      return;
    }
    _parentToken = QJsonDocument::fromJson(data).object().value("token").toString();
    if (_parentToken.isEmpty())
    {
      fail("The upload service did not return a folder token.");
      return;
    }
    _cachedSubfolderKey = _config.folderToken + '/' + _config.subfolder.trimmed();
    _cachedSubfolderToken = _parentToken;
    prepareUpload();
  });
}

void UploadTokenLog::prepareUpload()
{
  _step = QStringLiteral("preparing the upload");
  emit progress("Preparing", 0, _fileSize);

  QJsonObject body;
  body["file_name"] = _fileName;
  body["parent_type"] = kParentType;
  body["parent_node"] = _parentToken;
  body["size"] = static_cast<qint64>(_fileSize);

  _stepDetail = QString("file_name=%1, parent_type=%2, parent_node=%3, size=%4")
                    .arg(_fileName, kParentType, _parentToken)
                    .arg(_fileSize);
  QNetworkRequest request = jsonRequest(QString("%1/drive/v1/files/upload_prepare").arg(apiBase()), _token);
  _reply = _network->post(request, QJsonDocument(body).toJson(QJsonDocument::Compact));
  connect(_reply, &QNetworkReply::finished, this, [this]() {
    QNetworkReply* reply = _reply;
    reply->deleteLater();
    _reply = nullptr;
    if (!_busy)
    {
      return;
    }

    QByteArray data;
    if (!readEnvelope(reply, &data))
    {
      return;
    }
    const QJsonObject object = QJsonDocument::fromJson(data).object();
    _uploadId = object.value("upload_id").toString();
    _blockSize = object.value("block_size").toInt(4 * 1024 * 1024);
    _blockCount = object.value("block_num").toInt();
    if (_uploadId.isEmpty() || _blockSize <= 0 || _blockCount <= 0)
    {
      fail("The upload service did not accept the upload request.");
      return;
    }
    _nextSeq = 0;
    _partAttempts = 0;
    uploadNextPart();
  });
}

void UploadTokenLog::uploadNextPart()
{
  if (_nextSeq >= _blockCount)
  {
    finishUpload();
    return;
  }
  _step = QString("sending chunk %1 of %2").arg(_nextSeq + 1).arg(_blockCount);
  ++_partAttempts;

  // Read one block at a time rather than holding the whole file: these
  // logs run to hundreds of megabytes and the viewer already keeps a copy
  // of the one it has parsed.
  if (!_file->seek(static_cast<qint64>(_nextSeq) * _blockSize))
  {
    fail(QString("Could not read %1").arg(_fileName));
    return;
  }
  const QByteArray chunk = _file->read(_blockSize);
  if (chunk.isEmpty())
  {
    fail(QString("Unexpected end of %1").arg(_fileName));
    return;
  }

  auto* multiPart = new QHttpMultiPart(QHttpMultiPart::FormDataType);
  // Qt's own boundary is long, full of dots and underscores, and gets
  // quoted in the Content-Type header. Not every server parses that
  // shape, and a server that cannot parse the body has nothing better to
  // say than "Internal Error", so a short plain one is used instead -
  // with the header written to match it exactly, since Qt will not
  // reconcile the two if the header already names a boundary.
  const QByteArray boundary = "AutopilotToolsUploadBoundary";
  multiPart->setBoundary(boundary);
  multiPart->append(textPart("upload_id", _uploadId));
  multiPart->append(textPart("seq", QString::number(_nextSeq)));  // 0-based
  multiPart->append(textPart("size", QString::number(chunk.size())));

  QHttpPart filePart;
  filePart.setHeader(QNetworkRequest::ContentTypeHeader, "application/octet-stream");
  filePart.setHeader(QNetworkRequest::ContentDispositionHeader,
                     QString("form-data; name=\"file\"; filename=\"%1\"").arg(_fileName));
  filePart.setBody(chunk);
  multiPart->append(filePart);

  QNetworkRequest request{ QUrl(QString("%1/drive/v1/files/upload_part").arg(apiBase())) };
  request.setRawHeader("Authorization", QString("Bearer %1").arg(_token).toUtf8());
  request.setHeader(QNetworkRequest::ContentTypeHeader,
                    QString("multipart/form-data; boundary=%1").arg(QString::fromLatin1(boundary)));
  // These upload endpoints have a history of trouble with HTTP/2
  // (stream resets mid-body); this integration gains nothing from it.
#if QT_VERSION >= QT_VERSION_CHECK(5, 15, 0)
  request.setAttribute(QNetworkRequest::Http2AllowedAttribute, false);
#else
  request.setAttribute(QNetworkRequest::HTTP2AllowedAttribute, false);  // renamed in 5.15
#endif

  _reply = _network->post(request, multiPart);
  multiPart->setParent(_reply);

  const qint64 chunkSize = chunk.size();
  const qint64 base = _sentBytes;
  connect(_reply, &QNetworkReply::uploadProgress, this, [this, base](qint64 sent, qint64 total) {
    Q_UNUSED(total)
    emit progress(QString("Uploading part %1 of %2").arg(_nextSeq + 1).arg(_blockCount),
                  std::min(_fileSize, base + sent), _fileSize);
  });
  connect(_reply, &QNetworkReply::finished, this, [this, chunkSize]() {
    QNetworkReply* reply = _reply;
    reply->deleteLater();
    _reply = nullptr;
    if (!_busy)
    {
      return;
    }

    QString error;
    if (!readEnvelope(reply, nullptr, &error))
    {
      if (_partAttempts < kMaxPartAttempts)
      {
        emit progress(QString("Retrying chunk %1 of %2").arg(_nextSeq + 1).arg(_blockCount), _sentBytes,
                      _fileSize);
        QTimer::singleShot(kRetryDelayMs * _partAttempts, this, [this]() {
          if (_busy)
          {
            uploadNextPart();
          }
        });
        return;
      }
      fail(QString("%1 (gave up after %2 attempts)").arg(error).arg(kMaxPartAttempts));
      return;
    }
    _partAttempts = 0;
    _sentBytes += chunkSize;
    ++_nextSeq;
    emit progress(QString("Uploaded part %1 of %2").arg(_nextSeq).arg(_blockCount), _sentBytes, _fileSize);
    uploadNextPart();
  });
}

void UploadTokenLog::finishUpload()
{
  _step = QStringLiteral("finishing the upload");
  emit progress("Finishing", _fileSize, _fileSize);

  QJsonObject body;
  body["upload_id"] = _uploadId;
  body["block_num"] = _blockCount;

  QNetworkRequest request = jsonRequest(QString("%1/drive/v1/files/upload_finish").arg(apiBase()), _token);
  _reply = _network->post(request, QJsonDocument(body).toJson(QJsonDocument::Compact));
  connect(_reply, &QNetworkReply::finished, this, [this]() {
    QNetworkReply* reply = _reply;
    reply->deleteLater();
    _reply = nullptr;
    if (!_busy)
    {
      return;
    }

    QByteArray data;
    if (!readEnvelope(reply, &data))
    {
      return;
    }
    succeed(QJsonDocument::fromJson(data).object().value("file_token").toString());
  });
}
