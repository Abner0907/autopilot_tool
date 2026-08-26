#pragma once

#include <QByteArray>
#include <QObject>
#include <QString>

class QNetworkAccessManager;
class QNetworkReply;
class QFile;

// Uploads a log file to a the upload service (Lark) Drive folder, as
// <folder>/<subfolder>/<file name>.
//
// Everything goes through the chunked upload flow
// (upload_prepare -> upload_part xN -> upload_finish) rather than the
// single-shot files/upload_all, because that one is capped at 20 MB and a
// flight log is routinely ten times that. One code path covers both: a
// small file is simply one block.
//
// The whole thing is asynchronous - a 260 MB upload must not freeze the
// viewer - and strictly sequential, because the upload service documents upload_part
// as not supporting concurrent calls (5 QPS, 10k/day).
class UploadTokenLog : public QObject
{
  Q_OBJECT
public:
  struct Config
  {
    bool enabled = false;
    // Either a ready-made access token, or the app credentials to mint
    // one. Credentials are preferred when both are set: a "t-..." tenant
    // token expires after about two hours, so a pasted one stops working
    // the same afternoon, while app_id/app_secret keep working.
    QString token;
    QString appId;
    QString appSecret;
    // Destination. folderToken is the token out of the folder's URL
    // (.../drive/folder/<this>); subfolder is created inside it on first
    // use and reused after that. Blank uploads straight into the folder.
    QString folderToken;
    QString subfolder;

    bool hasCredentials() const { return !appId.isEmpty() && !appSecret.isEmpty(); }
    bool isUsable() const { return (!token.isEmpty() || hasCredentials()) && !folderToken.isEmpty(); }
  };

  // The destination is fixed for this build rather than configured: see
  // the values at the top of upload_token_log.cpp. The subfolder is this
  // machine's host name, so each machine's logs land in their own folder.
  static Config builtInConfig();
  // Accepts what people actually paste: the folder's whole URL, with or
  // without a query string, as well as the bare token. the upload service answers a
  // URL in this field with an unexplained "params error".
  static QString normaliseFolderToken(const QString& text);

  explicit UploadTokenLog(QObject* parent = nullptr);

  // Starts an upload. Does nothing (and reports why) if the configuration
  // is incomplete or another upload is already running.
  void upload(const QString& filePath, const Config& config);
  // Signs in and checks the destination folder can actually be reached,
  // reporting through finished() like an upload does. Lets the settings
  // be proved right where they are entered, instead of the next log open
  // being the thing that discovers they are wrong.
  void verify(const Config& config);
  bool busy() const { return _busy; }
  void cancel();

signals:
  // `stage` is a short human-readable description of the current step;
  // sent/total are bytes, and are 0/0 before the transfer proper starts.
  void progress(const QString& stage, qint64 sent, qint64 total);
  void finished(bool ok, const QString& message);

private:
  // Each step calls the next from its reply handler, so the sequence is
  // one chain of network round-trips with no blocking anywhere.
  void requestToken();
  void resolveSubfolder();
  void listFolderPage(const QString& pageToken);
  void createSubfolder();
  void prepareUpload();
  void uploadNextPart();
  void finishUpload();

  void start(const Config& config, bool verifyOnly);
  void succeedWith(const QString& message);
  void fail(const QString& message);
  // finished() is always emitted asynchronously, including for the
  // arguments-are-wrong cases that are decided before any request goes
  // out: a caller that sometimes hears back before upload() has returned
  // and sometimes long after is a trap worth not setting.
  void failLater(const QString& message);
  void succeed(const QString& fileToken);
  void reset();

  // Parses a the upload service envelope: non-zero "code" is an error, and its "msg"
  // is what the user needs to see. Returns false and reports on failure.
  // With `errorOut`, the failure is reported back to the caller instead
  // of ending the upload - which is what lets a chunk be retried.
  bool readEnvelope(QNetworkReply* reply, QByteArray* dataObject, QString* errorOut = nullptr);

  // Which request is in flight, named the way a person would say it.
  // the upload service answers a malformed request with a bare "params error", so
  // without this a failure says nothing about what to go and fix.
  QString _step;
  // What was sent for the current step, echoed back in the failure so a
  // wrong folder token is visible rather than guessed at.
  QString _stepDetail;

  QNetworkAccessManager* _network;
  Config _config;

  bool _busy = false;
  bool _verifyOnly = false;
  QString _filePath;
  QString _fileName;
  QFile* _file = nullptr;
  qint64 _fileSize = 0;

  QString _token;        // resolved access token
  QString _parentToken;  // folder the file actually goes into
  QString _uploadId;
  int _blockSize = 4 * 1024 * 1024;
  int _blockCount = 0;
  int _nextSeq = 0;
  int _partAttempts = 0;  // of the chunk currently being sent
  qint64 _sentBytes = 0;

  QNetworkReply* _reply = nullptr;
  // Resolved <folderToken>/<subfolder> tokens, so the folder is looked up
  // once rather than on every upload.
  QString _cachedSubfolderKey;
  QString _cachedSubfolderToken;
};
