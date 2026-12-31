#include "ramfs.hpp"

using namespace LibXR;

RamFS::RamFS(const char* name) : root_(name), bin_("bin") { root_.Add(bin_); }

char* RamFS::DuplicateName(const char* name)
{
  ASSERT(name != nullptr);

  char* name_buff = new char[strlen(name) + 1];
  strcpy(name_buff, name);
  return name_buff;
}

RamFS::FsNode::FsNode(FsNodeType node_type) : type_(node_type) {}

RamFS::FsNode::FsNode(const FsNode& other)
    : name_(other.name_), type_(other.type_), parent_(nullptr), next_(nullptr)
{
}

RamFS::File::File() : FsNode(FsNodeType::FILE), addr_(nullptr), arg_(nullptr), size_(0) {}

RamFS::File::File(const char* name) : File() { this->name_ = DuplicateName(name); }

int RamFS::File::Run(int argc, char** argv)
{
  ASSERT(file_type_ == FileType::EXEC);
  ASSERT(exec_ != nullptr);
  return exec_(arg_, argc, argv);
}

RamFS::Custom::Custom() : FsNode(FsNodeType::CUSTOM) {}

RamFS::Custom::Custom(const char* name, uint32_t kind, void* context) : Custom()
{
  this->name_ = DuplicateName(name);
  this->kind_ = kind;
  this->context_ = context;
}

RamFS::Dir::Dir() : FsNode(FsNodeType::DIR) {}

RamFS::Dir::Dir(const char* name) : Dir() { this->name_ = DuplicateName(name); }

void RamFS::Dir::AddNode(FsNode& node)
{
  ASSERT(node.name_ != nullptr);
#ifdef LIBXR_DEBUG_BUILD
  ASSERT(node.parent_ == nullptr);
  ASSERT(node.next_.load(std::memory_order_relaxed) == nullptr);
#endif

  node.parent_ = this;

  FsNode* checked_head = head_.load(std::memory_order_acquire);
#ifdef LIBXR_DEBUG_BUILD
  for (FsNode* pos = checked_head; pos != nullptr;
       pos = pos->next_.load(std::memory_order_acquire))
  {
    ASSERT(strcmp(pos->name_, node.name_) != 0);
  }
#endif

  for (;;)
  {
    node.next_.store(checked_head, std::memory_order_relaxed);
    FsNode* expected = checked_head;
    if (head_.compare_exchange_weak(expected, &node, std::memory_order_release,
                                    std::memory_order_acquire))
    {
      return;
    }

#ifdef LIBXR_DEBUG_BUILD
    for (FsNode* pos = expected; pos != checked_head;
         pos = pos->next_.load(std::memory_order_acquire))
    {
      ASSERT(strcmp(pos->name_, node.name_) != 0);
    }
#endif
    checked_head = expected;
  }
}

RamFS::FsNode* RamFS::Dir::FindNode(const char* name)
{
  if (name == nullptr)
  {
    return nullptr;
  }

  for (FsNode* pos = head_.load(std::memory_order_acquire); pos != nullptr;
       pos = pos->next_.load(std::memory_order_acquire))
  {
    if (strcmp(pos->name_, name) == 0)
    {
      return pos;
    }
  }

  return nullptr;
}

RamFS::FsNode* RamFS::Dir::FindNodeByType(const char* name, FsNodeType type)
{
  auto* ans = FindNode(name);
  if (ans == nullptr || ans->GetNodeType() != type)
  {
    return nullptr;
  }
  return ans;
}

RamFS::FsNode* RamFS::Dir::FindNodeRevByType(const char* name, FsNodeType type)
{
  auto* ans = FindNodeByType(name, type);
  if (ans != nullptr)
  {
    return ans;
  }

  Foreach(
      [&](FsNode& node)
      {
        if (node.GetNodeType() != FsNodeType::DIR)
        {
          return ErrorCode::OK;
        }

        ans = static_cast<Dir&>(node).FindNodeRevByType(name, type);
        return ans != nullptr ? ErrorCode::FAILED : ErrorCode::OK;
      });
  return ans;
}

RamFS::File* RamFS::Dir::FindFile(const char* name)
{
  return static_cast<File*>(FindNodeByType(name, FsNodeType::FILE));
}

RamFS::File* RamFS::Dir::FindFileRev(const char* name)
{
  return static_cast<File*>(FindNodeRevByType(name, FsNodeType::FILE));
}

RamFS::Dir* RamFS::Dir::FindDir(const char* name)
{
  if (name == nullptr)
  {
    return nullptr;
  }

  if (name[0] == '.' && name[1] == '\0')
  {
    return this;
  }

  if (name[0] == '.' && name[1] == '.' && name[2] == '\0')
  {
    return parent_;
  }

  return static_cast<Dir*>(FindNodeByType(name, FsNodeType::DIR));
}

RamFS::Dir* RamFS::Dir::FindDirRev(const char* name)
{
  if (name == nullptr)
  {
    return nullptr;
  }

  if (name[0] == '.' && name[1] == '\0')
  {
    return this;
  }

  if (name[0] == '.' && name[1] == '.' && name[2] == '\0')
  {
    return parent_;
  }

  return static_cast<Dir*>(FindNodeRevByType(name, FsNodeType::DIR));
}

RamFS::Custom* RamFS::Dir::FindCustom(const char* name)
{
  return static_cast<Custom*>(FindNodeByType(name, FsNodeType::CUSTOM));
}

RamFS::Custom* RamFS::Dir::FindCustomRev(const char* name)
{
  return static_cast<Custom*>(FindNodeRevByType(name, FsNodeType::CUSTOM));
}
