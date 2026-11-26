#pragma once

#include <cstdint>
#include <map>
#include <string>

// Engine-independent sending state, used by the staged Unreal wrapper and the
// executable host tests. No HTTP, JSON interpretation, or cargo calculation here.
// Persistence currently targets macOS/POSIX; this is not a Windows implementation.
namespace FreqSurveyOutbox
{
enum class State : std::uint32_t { Pending, Delivered, NeedsReview, RetryExhausted };
enum class Verb { Reconcile, Send };
enum class Outcome { MatchingReceipt, Missing, Retryable, Rejected, Conflict };
enum class Poll { Idle, Ready, Error };

struct Record
{
    std::string Id;
    std::string Body; // Immutable UTF-8 API event, including original source time.
    State Status = State::Pending;
    std::uint32_t Attempts = 0;
    std::string LastError;
};

struct Action
{
    Verb Operation = Verb::Reconcile;
    std::string Id;
    std::string Body;
};

struct Options
{
    std::uint32_t MaxAttempts = 32; // Total requests per event, including GETs.
    std::uint32_t MaxRecords = 50000; // Includes retained delivery receipts.
};

class Outbox
{
public:
    explicit Outbox(Options InOptions = {}) : Config(InOptions) {}
    ~Outbox();
    Outbox(const Outbox&) = delete;
    Outbox& operator=(const Outbox&) = delete;

    // One owner and one request at a time. NowMs is process monotonic time;
    // after reopening, pending events restart with reconciliation and backoff.
    bool Open(const std::string& Directory, std::uint64_t NowMs, std::string& Error);
    bool Enqueue(const std::string& Id, const std::string& Body, std::string& Error);
    Poll Next(std::uint64_t NowMs, Action& Request, std::string& Error);
    bool Complete(Outcome Result, const std::string& Detail, std::uint64_t NowMs, std::string& Error);
    bool Cancel(std::uint64_t NowMs, std::string& Error);
    // Retain delivered files durably on disk; remove only those records from
    // the active memory set. Pending/review/exhausted records are never retired.
    bool ArchiveDelivered(std::string& Error);
    bool IsBusy() const { return !ActiveId.empty(); }
    bool IsFaulted() const { return Faulted; }
    const std::map<std::string, Record>& Records() const { return Saved; }
    static bool ValidId(const std::string& Id);

private:
    bool Persist(const Record& Entry, std::string& Error);
    bool Usable(std::string& Error) const;
    static std::uint64_t Backoff(std::uint32_t Attempts);
    Options Config;
    int DirectoryFd = -1;
    int LockFd = -1;
    int ArchiveFd = -1;
    bool Faulted = false;
    std::string StorageFailure; // First failing atomic stage survives later close/status operations.
    std::map<std::string, Record> Saved;
    std::map<std::string, std::uint64_t> Due;
    std::map<std::string, Verb> NextOperation;
    std::string ActiveId;
    Verb ActiveOperation = Verb::Reconcile;
    std::uint64_t TempSequence = 0;
};
}
