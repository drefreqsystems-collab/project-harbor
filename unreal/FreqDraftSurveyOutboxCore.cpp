#include "FreqDraftSurveyOutboxCore.h"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

namespace FreqSurveyOutbox
{
namespace
{
// Full native cargo identity snapshots remain bounded to the harbor API's 1 MiB limit.
constexpr std::size_t MaxBody = 1048576;
constexpr std::size_t MaxFile = MaxBody + 1024;
constexpr const char* Suffix = ".freqevt";

void Put32(std::string& Bytes, std::uint32_t Value)
{
    for (int I = 0; I < 4; ++I) Bytes.push_back(static_cast<char>((Value >> (I * 8)) & 255));
}
void PutString(std::string& Bytes, const std::string& Value)
{
    Put32(Bytes, static_cast<std::uint32_t>(Value.size()));
    Bytes += Value;
}
std::uint64_t Checksum(const std::string& Bytes)
{
    // Corruption detection, not authentication or a cryptographic signature.
    std::uint64_t Value = 14695981039346656037ULL;
    for (unsigned char Byte : Bytes) { Value ^= Byte; Value *= 1099511628211ULL; }
    return Value;
}
std::string Encode(const Record& Entry)
{
    std::string Bytes = "FREQOUT1";
    Put32(Bytes, static_cast<std::uint32_t>(Entry.Status));
    Put32(Bytes, Entry.Attempts);
    PutString(Bytes, Entry.Id); PutString(Bytes, Entry.Body); PutString(Bytes, Entry.LastError);
    const auto Sum = Checksum(Bytes);
    for (int I = 0; I < 8; ++I) Bytes.push_back(static_cast<char>((Sum >> (I * 8)) & 255));
    return Bytes;
}
bool Decode(const std::string& Bytes, Record& Entry)
{
    if (Bytes.size() < 36 || Bytes.size() > MaxFile || Bytes.substr(0, 8) != "FREQOUT1") return false;
    const std::size_t End = Bytes.size() - 8;
    std::uint64_t Sum = 0;
    for (int I = 0; I < 8; ++I) Sum |= std::uint64_t(static_cast<unsigned char>(Bytes[End + I])) << (I * 8);
    if (Checksum(Bytes.substr(0, End)) != Sum) return false;
    std::size_t Offset = 8;
    const auto Get32 = [&](std::uint32_t& Value)
    {
        if (Offset + 4 > End) return false;
        Value = 0;
        for (int I = 0; I < 4; ++I) Value |= std::uint32_t(static_cast<unsigned char>(Bytes[Offset++])) << (I * 8);
        return true;
    };
    const auto GetString = [&](std::string& Value, std::size_t Limit)
    {
        std::uint32_t Length = 0;
        if (!Get32(Length) || Length > Limit || Length > End - Offset) return false;
        Value = Bytes.substr(Offset, Length); Offset += Length; return true;
    };
    std::uint32_t Status = 0;
    if (!Get32(Status) || Status > 3 || !Get32(Entry.Attempts) || Entry.Attempts > 200
        || !GetString(Entry.Id, 120) || !GetString(Entry.Body, MaxBody)
        || !GetString(Entry.LastError, 240) || Offset != End
        || !Outbox::ValidId(Entry.Id) || Entry.Body.empty()) return false;
    Entry.Status = static_cast<State>(Status);
    return true;
}
bool Sync(int Fd)
{
    int Result;
    do { Result = fsync(Fd); } while (Result < 0 && errno == EINTR);
    return Result == 0;
}
bool ReadRecord(int DirectoryFd, const std::string& Name, Record& Entry)
{
    const int Fd = openat(DirectoryFd, Name.c_str(), O_RDONLY | O_NOFOLLOW | O_CLOEXEC | O_NONBLOCK);
    if (Fd < 0) return false;
    struct stat Info{};
    bool Ok = fstat(Fd, &Info) == 0 && S_ISREG(Info.st_mode) && Info.st_size >= 0
        && static_cast<std::uint64_t>(Info.st_size) <= MaxFile;
    std::string Bytes;
    if (Ok)
    {
        Bytes.resize(static_cast<std::size_t>(Info.st_size));
        std::size_t Offset = 0;
        while (Offset < Bytes.size())
        {
            const auto Count = read(Fd, &Bytes[Offset], Bytes.size() - Offset);
            if (Count < 0 && errno == EINTR) continue;
            if (Count <= 0) { Ok = false; break; }
            Offset += static_cast<std::size_t>(Count);
        }
    }
    close(Fd);
    return Ok && Decode(Bytes, Entry);
}
}

Outbox::~Outbox()
{
    if (LockFd >= 0) { flock(LockFd, LOCK_UN); close(LockFd); }
    if (ArchiveFd >= 0) close(ArchiveFd);
    if (DirectoryFd >= 0) close(DirectoryFd);
}

bool Outbox::ValidId(const std::string& Id)
{
    const auto AlphaNum = [](unsigned char C)
    { return (C >= 'a' && C <= 'z') || (C >= 'A' && C <= 'Z') || (C >= '0' && C <= '9'); };
    if (Id.empty() || Id.size() > 120 || !AlphaNum(Id.front())) return false;
    return std::all_of(Id.begin(), Id.end(), [&](unsigned char C) { return AlphaNum(C) || C == '_' || C == '-'; });
}

std::uint64_t Outbox::Backoff(std::uint32_t Attempts)
{
    return Attempts == 0 ? 0 : std::min<std::uint64_t>(30000, 1000ULL << std::min<std::uint32_t>(Attempts - 1, 5));
}

bool Outbox::Usable(std::string& Error) const
{
    Error.clear();
    if (Faulted || DirectoryFd < 0 || LockFd < 0)
    { Error = StorageFailure.empty() ? "outbox_unavailable: reopen only after resolving storage/ownership failure" : StorageFailure; return false; }
    return true;
}

bool Outbox::Open(const std::string& Directory, std::uint64_t NowMs, std::string& Error)
{
    Error.clear();
    if (DirectoryFd >= 0 || Config.MaxAttempts < 2 || Config.MaxAttempts > 200
        || Config.MaxRecords == 0 || Config.MaxRecords > 50000 || Directory.empty())
    { Error = "invalid_outbox_configuration"; return false; }
    std::error_code Ec;
    std::filesystem::create_directories(Directory, Ec);
    if (Ec) { Error = "outbox_directory: " + Ec.message(); return false; }
    DirectoryFd = open(Directory.c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    if (DirectoryFd < 0) { Error = "outbox_directory_open_failed"; return false; }
    LockFd = openat(DirectoryFd, ".owner.lock", O_CREAT | O_RDWR | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (LockFd < 0 || flock(LockFd, LOCK_EX | LOCK_NB) != 0)
    { Faulted = true; Error = "outbox_already_owned_or_lock_failed"; return false; }
    // Ensure a newly created queue directory entry is durable before accepting input.
    const auto Parent = std::filesystem::path(Directory).parent_path();
    const int ParentFd = open(Parent.empty() ? "." : Parent.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    const bool ParentSynced = ParentFd >= 0 && Sync(ParentFd);
    if (ParentFd >= 0) close(ParentFd);
    if (!ParentSynced) { Faulted = true; Error = "outbox_parent_sync_failed"; return false; }
    if (mkdirat(DirectoryFd, "delivered", 0700) != 0 && errno != EEXIST)
    { Faulted = true; Error = "outbox_archive_create_failed"; return false; }
    ArchiveFd = openat(DirectoryFd, "delivered", O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    if (ArchiveFd < 0 || !Sync(DirectoryFd))
    { Faulted = true; Error = "outbox_archive_open_failed"; return false; }
    auto Iterator = std::filesystem::directory_iterator(Directory, Ec);
    const auto End = std::filesystem::directory_iterator();
    while (!Ec && Iterator != End)
    {
        const auto Path = Iterator->path();
        if (Path.extension() == Suffix)
        {
            Record Entry;
            if (!ReadRecord(DirectoryFd, Path.filename().string(), Entry)
                || Path.filename().string() != Entry.Id + Suffix || Saved.size() >= Config.MaxRecords)
            { Faulted = true; Error = "outbox_corrupt_or_over_capacity: " + Path.filename().string(); return false; }
            Saved.emplace(Entry.Id, Entry);
            Due[Entry.Id] = NowMs + Backoff(Entry.Attempts);
            NextOperation[Entry.Id] = Verb::Reconcile;
        }
        Iterator.increment(Ec);
    }
    if (Ec) { Faulted = true; Error = "outbox_directory_read_failed"; return false; }
    return true;
}

bool Outbox::Persist(const Record& Entry, std::string& Error)
{
    const auto Bytes = Encode(Entry);
    const std::string Temporary = ".pending-" + std::to_string(getpid()) + "-" + std::to_string(++TempSequence);
    const char* FailedOperation = nullptr;
    int FailedErrno = 0;
    bool Renamed = false;
    bool Ok = true;
    std::size_t Offset = 0;
    const auto Fail = [&](const char* Operation, int Code)
    {
        // Snapshot the first failure at its syscall. close or later status writes
        // must not replace the error which actually stopped this transition.
        if (!FailedOperation) { FailedOperation = Operation; FailedErrno = Code; }
        Ok = false;
    };
    const int Fd = openat(DirectoryFd, Temporary.c_str(), O_CREAT | O_EXCL | O_WRONLY | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (Fd < 0) Fail("openat_temporary", errno);
    while (Ok && Offset < Bytes.size())
    {
        const auto Count = write(Fd, Bytes.data() + Offset, Bytes.size() - Offset);
        if (Count < 0 && errno == EINTR) continue;
        if (Count <= 0) { Fail("write", Count < 0 ? errno : EIO); break; }
        Offset += static_cast<std::size_t>(Count);
    }
    if (Ok && !Sync(Fd)) Fail("fsync_file", errno);
    if (Fd >= 0 && close(Fd) != 0) Fail("close_file", errno);
    if (Ok)
    {
        if (renameat(DirectoryFd, Temporary.c_str(), DirectoryFd, (Entry.Id + Suffix).c_str()) != 0) Fail("renameat", errno);
        else Renamed = true;
    }
    if (Ok && !Sync(DirectoryFd)) Fail("fsync_directory", errno);
    if (!Ok)
    {
        // A rename may already have completed. Never claim acceptance or dispatch
        // after uncertain persistence; retain data and require reopening/review.
        Faulted = true;
        StorageFailure = "outbox_storage_failed: op=" + std::string(FailedOperation ? FailedOperation : "unknown")
            + " errno=" + std::to_string(FailedErrno) + " (" + std::strerror(FailedErrno) + ")"
            + " written=" + std::to_string(Offset) + "/" + std::to_string(Bytes.size())
            + " renamed=" + (Renamed ? "1" : "0") + " temp=" + Temporary + " event=" + Entry.Id + "; retained; no further dispatch";
        Error = StorageFailure;
        return false;
    }
    return true;
}

bool Outbox::Enqueue(const std::string& Id, const std::string& Body, std::string& Error)
{
    if (!Usable(Error)) return false;
    if (!ValidId(Id) || Body.empty() || Body.size() > MaxBody)
    { Error = "invalid_event_id_or_body_size"; return false; }
    const auto Existing = Saved.find(Id);
    if (Existing != Saved.end())
    {
        if (Existing->second.Body != Body) { Error = "event_conflict: original payload retained"; return false; }
        return true;
    }
    const std::string ArchiveName = Id + Suffix;
    struct stat ArchivedInfo{};
    if (fstatat(ArchiveFd, ArchiveName.c_str(), &ArchivedInfo, AT_SYMLINK_NOFOLLOW) == 0)
    {
        Record Archived;
        if (!ReadRecord(ArchiveFd, ArchiveName, Archived) || Archived.Id != Id || Archived.Status != State::Delivered)
        { Faulted = true; Error = "outbox_archived_record_corrupt"; return false; }
        if (Archived.Body != Body) { Error = "event_conflict: archived original payload retained"; return false; }
        return true;
    }
    if (errno != ENOENT) { Faulted = true; Error = "outbox_archive_lookup_failed"; return false; }
    if (Saved.size() >= Config.MaxRecords) { Error = "outbox_capacity_reached: no record was discarded"; return false; }
    Record Entry; Entry.Id = Id; Entry.Body = Body;
    if (!Persist(Entry, Error)) return false;
    Saved.emplace(Id, Entry); Due[Id] = 0; NextOperation[Id] = Verb::Reconcile;
    return true;
}

Poll Outbox::Next(std::uint64_t NowMs, Action& Request, std::string& Error)
{
    if (!Usable(Error)) return Poll::Error;
    if (IsBusy()) { Error = "request_in_flight"; return Poll::Error; }
    for (auto& Pair : Saved)
    {
        Record Entry = Pair.second;
        if (Entry.Status != State::Pending || Due[Entry.Id] > NowMs) continue;
        if (Entry.Attempts >= Config.MaxAttempts)
        {
            Entry.Status = State::RetryExhausted;
            Entry.LastError = "request budget exhausted; retained for explicit review";
            if (!Persist(Entry, Error)) return Poll::Error;
            Pair.second = Entry; continue;
        }
        ++Entry.Attempts;
        // This write precedes dispatch. A crash at any later point consumes this
        // attempt and restarts with GET, including a crash after a successful POST.
        if (!Persist(Entry, Error)) return Poll::Error;
        Pair.second = Entry;
        ActiveId = Entry.Id; ActiveOperation = NextOperation[Entry.Id];
        Request = {ActiveOperation, Entry.Id, Entry.Body};
        return Poll::Ready;
    }
    return Poll::Idle;
}

bool Outbox::Complete(Outcome Result, const std::string& Detail, std::uint64_t NowMs, std::string& Error)
{
    if (!Usable(Error)) return false;
    if (!IsBusy()) { Error = "no_active_request"; return false; }
    Record Entry = Saved.at(ActiveId);
    Entry.LastError = Detail.substr(0, 240);
    Verb Following = Verb::Reconcile;
    std::uint64_t Delay = Backoff(Entry.Attempts);
    if (Result == Outcome::MatchingReceipt) { Entry.Status = State::Delivered; Entry.LastError.clear(); }
    else if (Result == Outcome::Rejected || Result == Outcome::Conflict
        || (Result == Outcome::Missing && ActiveOperation == Verb::Send)) Entry.Status = State::NeedsReview;
    else if (Entry.Attempts >= Config.MaxAttempts) Entry.Status = State::RetryExhausted;
    else if (Result == Outcome::Missing) { Following = Verb::Send; Delay = 0; }
    if (!Persist(Entry, Error)) return false;
    Saved[Entry.Id] = Entry; Due[Entry.Id] = NowMs + Delay; NextOperation[Entry.Id] = Following;
    ActiveId.clear();
    return true;
}

bool Outbox::Cancel(std::uint64_t NowMs, std::string& Error)
{
    if (!Usable(Error)) return false;
    if (!IsBusy()) return true;
    return Complete(Outcome::Retryable, "cancelled; outcome unknown until reconciliation", NowMs, Error);
}

bool Outbox::ArchiveDelivered(std::string& Error)
{
    if (!Usable(Error)) return false;
    for (auto It = Saved.begin(); It != Saved.end();)
    {
        const Record& Entry = It->second;
        if (Entry.Status != State::Delivered) { ++It; continue; }
        const std::string Name = Entry.Id + Suffix;
        // Link, sync the retained copy, then remove/sync the active directory.
        // A crash can leave both names; reopening safely repeats this operation.
        bool Ok = linkat(DirectoryFd, Name.c_str(), ArchiveFd, Name.c_str(), 0) == 0;
        if (!Ok && errno == EEXIST)
        {
            Record Retained;
            Ok = ReadRecord(ArchiveFd, Name, Retained) && Encode(Retained) == Encode(Entry);
        }
        Ok = Ok && Sync(ArchiveFd);
        if (Ok) Ok = unlinkat(DirectoryFd, Name.c_str(), 0) == 0 && Sync(DirectoryFd);
        if (!Ok) { Faulted = true; Error = "outbox_archive_failed: accepted records retained; review storage before dispatch"; return false; }
        Due.erase(Entry.Id); NextOperation.erase(Entry.Id); It = Saved.erase(It);
    }
    return true;
}
}
